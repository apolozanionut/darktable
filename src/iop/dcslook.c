/*
    This file is part of darktable,
    Copyright (C) 2026 darktable developers.

    darktable is free software: you can redistribute it and/or modify
    it under the terms of the GNU General Public License as published by
    the Free Software Foundation, either version 3 of the License, or
    (at your option) any later version.

    darktable is distributed in the hope that it will be useful,
    but WITHOUT ANY WARRANTY; without even the implied warranty of
    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
    GNU General Public License for more details.

    You should have received a copy of the GNU General Public License
    along with darktable.  If not, see <http://www.gnu.org/licenses/>.
*/

/* Renders a picture from any camera the way the Kodak DCS cameras and their
   raw converter did.

   That converter kept a picture as scene light in ERIMM RGB, a logarithmic
   encoding with the ROMM (ProPhoto) primaries, and turned it into a finished
   picture with two ICC profiles one after the other:

     look        ERIMM RGB to Lab: the tone scale and the color character
     tone curve  Lab to Lab, one per camera model

   What the camera reported for a color was not exact either, and that is part
   of its character, so one 3x3 matrix stands for the sensor.

   None of these tables is part of darktable. The module reads them from
   "kodak_dcs" in the user configuration directory:

     *.icm, *.icc   the looks, and one profile of class "abst", the tone curve
     sensor.txt     optional: the nine numbers of the sensor matrix, row by
                    row, linear ROMM RGB in and out. Without it the sensor
                    step does nothing. */

#include "bauhaus/bauhaus.h"
#include "common/darktable.h"
#include "common/file_location.h"
#include "common/iop_profile.h"
#include "common/math.h"
#include "control/control.h"
#include "develop/imageop.h"
#include "develop/imageop_gui.h"
#include "gui/gtk.h"
#include "iop/iop_api.h"

#include <gtk/gtk.h>
#include <stdlib.h>

DT_MODULE_INTROSPECTION(1, dt_iop_dcslook_params_t)

#define DCSLOOK_DIR "kodak_dcs"
#define DCSLOOK_DEFAULT "DCSPortraitLook.icm"
#define DCSLOOK_NAME_LEN 128

typedef struct dt_iop_dcslook_params_t
{
  char look[DCSLOOK_NAME_LEN]; // file name of the look, without its directory
  float exposure;              // $MIN: -4.0 $MAX: 4.0 $DEFAULT: 0.0 $DESCRIPTION: "exposure"
} dt_iop_dcslook_params_t;

// the A2B0 table of one profile: a curve per channel, a grid, a curve per channel
typedef struct dcslook_table_t
{
  int grid, n_in, n_out;
  float *in, *clut, *out; // one allocation, owned by in
} dcslook_table_t;

typedef struct dt_iop_dcslook_data_t
{
  gboolean ready;
  float gain;
  float sensor[3][3];
  float tint[2]; // a and b the tone curve gives to a neutral
  dcslook_table_t look, tone;
} dt_iop_dcslook_data_t;

typedef struct dt_iop_dcslook_gui_data_t
{
  GtkWidget *look, *exposure;
  GList *files; // char *, in the order of the combobox
} dt_iop_dcslook_gui_data_t;

static const float _white[3] = { 0.9642f, 1.0f, 0.8249f }; // D50
// linear ROMM RGB to XYZ D50 and back
static const float _romm_to_xyz[3][3] = { { 0.7977f, 0.1352f, 0.0313f },
                                          { 0.2880f, 0.7119f, 0.0001f },
                                          { 0.0000f, 0.0000f, 0.8249f } };
static const float _xyz_to_romm[3][3] = { {  1.345887f, -0.255603f, -0.051037f },
                                          { -0.544480f,  1.508096f,  0.020477f },
                                          {  0.000000f,  0.000000f,  1.212268f } };

const char *name()
{
  return _("kodak dcs look");
}

const char *aliases()
{
  return _("digital camera|kodak|14n|profile|icc|emulation");
}

const char **description(dt_iop_module_t *self)
{
  return dt_iop_set_description(self, _("render the picture like a Kodak DCS camera"),
                                _("creative"),
                                _("linear, RGB, scene-referred"),
                                _("non-linear, Lab"),
                                _("linear, RGB, display-referred"));
}

int flags()
{
  return IOP_FLAGS_INCLUDE_IN_STYLES | IOP_FLAGS_SUPPORTS_BLENDING | IOP_FLAGS_ALLOW_TILING;
}

int default_group()
{
  return IOP_GROUP_TONE | IOP_GROUP_TECHNICAL;
}

dt_iop_colorspace_type_t default_colorspace(dt_iop_module_t *self,
                                            dt_dev_pixelpipe_t *pipe,
                                            dt_dev_pixelpipe_iop_t *piece)
{
  return IOP_CS_RGB;
}

static char *_profile_path(const char *const file)
{
  char config[PATH_MAX] = { 0 };
  dt_loc_get_user_config_dir(config, sizeof(config));
  return g_build_filename(config, DCSLOOK_DIR, file, NULL);
}

static inline uint32_t _be32(const uint8_t *const p)
{
  return ((uint32_t)p[0] << 24) | (p[1] << 16) | (p[2] << 8) | p[3];
}

static inline uint32_t _be16(const uint8_t *const p)
{
  return (p[0] << 8) | p[1];
}

static gboolean _profile_read(const char *const file,
                              uint8_t **buf,
                              gsize *len)
{
  char *path = _profile_path(file);
  const gboolean ok = g_file_get_contents(path, (gchar **)buf, len, NULL);
  g_free(path);
  if(!ok) return FALSE;
  if(*len > 132 && !memcmp(*buf + 36, "acsp", 4)) return TRUE;
  g_free(*buf);
  *buf = NULL;
  return FALSE;
}

// a tag of an ICC profile; NULL when it is missing or runs past the file
static const uint8_t *_profile_tag(const uint8_t *const buf,
                                   const gsize len,
                                   const char *const sig,
                                   gsize *size)
{
  const uint32_t count = _be32(buf + 128);
  for(uint32_t i = 0; i < count && 132 + 12 * ((gsize)i + 1) <= len; i++)
  {
    const uint8_t *const t = buf + 132 + 12 * (gsize)i;
    const gsize offset = _be32(t + 4);
    const gsize bytes = _be32(t + 8);
    if(memcmp(t, sig, 4)) continue;
    if(offset > len || bytes > len - offset) return NULL;
    *size = bytes;
    return buf + offset;
  }
  return NULL;
}

static void _table_free(dcslook_table_t *t)
{
  dt_free_align(t->in);
  memset(t, 0, sizeof(*t));
}

// only what these profiles use: a 16 bit table from three channels to Lab
static gboolean _table_load(const char *const file,
                            const char *const space,
                            dcslook_table_t *t)
{
  uint8_t *buf = NULL;
  gsize len = 0, size = 0;
  gboolean ok = FALSE;

  if(!_profile_read(file, &buf, &len)) return FALSE;
  const uint8_t *const p = _profile_tag(buf, len, "A2B0", &size);

  if(p && size > 52 && !memcmp(buf + 16, space, 4) && !memcmp(buf + 20, "Lab ", 4)
     && !memcmp(p, "mft2", 4) && p[8] == 3 && p[9] == 3 && p[10] > 1)
  {
    const int grid = p[10];
    const int n_in = _be16(p + 48);
    const int n_out = _be16(p + 50);
    const size_t nodes = (size_t)grid * grid * grid * 3;
    const size_t total = 3 * (size_t)n_in + nodes + 3 * (size_t)n_out;
    if(n_in > 1 && n_out > 1 && 52 + 2 * total <= size)
    {
      t->in = dt_alloc_align_float(total);
      if(t->in)
      {
        for(size_t k = 0; k < total; k++)
          t->in[k] = _be16(p + 52 + 2 * k) / 65535.0f;
        t->clut = t->in + 3 * n_in;
        t->out = t->clut + nodes;
        t->grid = grid;
        t->n_in = n_in;
        t->n_out = n_out;
        ok = TRUE;
      }
    }
  }
  g_free(buf);
  return ok;
}

static inline float _curve(const float *const curve,
                           const int n,
                           const float x)
{
  const float pos = CLAMPF(x, 0.0f, 1.0f) * (n - 1);
  const int i = MIN((int)pos, n - 2);
  return curve[i] + (pos - i) * (curve[i + 1] - curve[i]);
}

// tetrahedral, as the converter did it: trilinear is off by up to half a dE
static inline void _table_apply(const dcslook_table_t *const t,
                                const float in[3],
                                float out[3])
{
  const int g = t->grid;
  const int stride[3] = { 3 * g * g, 3 * g, 3 };
  float f[3];
  int base = 0;
  for(int c = 0; c < 3; c++)
  {
    const float pos = CLAMPF(_curve(t->in + c * t->n_in, t->n_in, in[c]), 0.0f, 1.0f) * (g - 1);
    const int i = MIN((int)pos, g - 2);
    f[c] = pos - i;
    base += i * stride[c];
  }

  // walk from the lower corner to the upper one, along the largest fraction first
  int first = 0, second = 1, third = 2;
  if(f[first] < f[second]) { const int s = first; first = second; second = s; }
  if(f[second] < f[third]) { const int s = second; second = third; third = s; }
  if(f[first] < f[second]) { const int s = first; first = second; second = s; }

  const float *const p0 = t->clut + base;
  const float *const p1 = p0 + stride[first];
  const float *const p2 = p1 + stride[second];
  const float *const p3 = p2 + stride[third];
  const float w0 = 1.0f - f[first];
  const float w1 = f[first] - f[second];
  const float w2 = f[second] - f[third];
  const float w3 = f[third];
  for(int c = 0; c < 3; c++)
    out[c] = _curve(t->out + c * t->n_out, t->n_out,
                    w0 * p0[c] + w1 * p1[c] + w2 * p2[c] + w3 * p3[c]);
}

// ERIMM: 5.5 decades from .001 to 316.2 times the light of a white surface,
// linear below e times the lower end
static inline float _erimm_encode(const float x)
{
  const float break_in = 0.0027182818f;
  const float break_out = 0.0789626f; // log10(e) / 5.5
  return x > break_in ? (log10f(x) + 3.0f) / 5.5f
                      : MAX(x, 0.0f) * (break_out / break_in);
}

// 16 bit Lab of ICC version 2: L 0..100 on 0..0xff00, a and b in steps of 1/256
static inline void _pcs_to_lab(const float v[3],
                               float Lab[3])
{
  Lab[0] = v[0] * (100.0f * 65535.0f / 65280.0f);
  Lab[1] = v[1] * (65535.0f / 256.0f) - 128.0f;
  Lab[2] = v[2] * (65535.0f / 256.0f) - 128.0f;
}

static inline float _lab_f_inv(const float f)
{
  return f > 6.0f / 29.0f ? f * f * f : (f - 4.0f / 29.0f) * (108.0f / 841.0f);
}

static inline void _lab_to_xyz(const float Lab[3],
                               float XYZ[3])
{
  const float fy = (Lab[0] + 16.0f) / 116.0f;
  XYZ[0] = _white[0] * _lab_f_inv(fy + Lab[1] / 500.0f);
  XYZ[1] = _white[1] * _lab_f_inv(fy);
  XYZ[2] = _white[2] * _lab_f_inv(fy - Lab[2] / 200.0f);
}

static inline void _mul(const float m[3][3],
                        const float v[3],
                        float out[3])
{
  for(int i = 0; i < 3; i++)
    out[i] = m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2];
}

static void _mul_mat(const float a[3][3],
                     const float b[3][3],
                     float out[3][3])
{
  for(int i = 0; i < 3; i++)
    for(int j = 0; j < 3; j++)
      out[i][j] = a[i][0] * b[0][j] + a[i][1] * b[1][j] + a[i][2] * b[2][j];
}

static void _sensor_load(float m[3][3])
{
  for(int i = 0; i < 3; i++)
    for(int j = 0; j < 3; j++) m[i][j] = i == j;

  char *path = _profile_path("sensor.txt");
  gchar *text = NULL;
  if(g_file_get_contents(path, &text, NULL, NULL))
  {
    float v[9];
    const char *s = text;
    int n = 0;
    for(; n < 9; n++)
    {
      gchar *end = NULL;
      v[n] = g_ascii_strtod(s, &end);
      if(end == s || !dt_isfinite(v[n])) break;
      s = end;
    }
    if(n == 9)
      memcpy(m, v, sizeof(v));
    else
      dt_print(DT_DEBUG_ALWAYS, "[dcslook] `%s' does not start with nine numbers", path);
  }
  g_free(text);
  g_free(path);
}

// what a profile is, from its header: 'scnr' is a look, 'abst' the tone curve
static gboolean _profile_class(const char *const file,
                               const char *const cls,
                               char **label)
{
  uint8_t *buf = NULL;
  gsize len = 0, size = 0;
  if(!_profile_read(file, &buf, &len)) return FALSE;
  const gboolean match = !memcmp(buf + 12, cls, 4) && !memcmp(buf + 20, "Lab ", 4)
    && _profile_tag(buf, len, "A2B0", &size);
  if(match && label)
  {
    const uint8_t *const d = _profile_tag(buf, len, "desc", &size);
    if(d && size > 12 && !memcmp(d, "desc", 4))
      *label = g_strndup((const char *)d + 12, MIN((gsize)_be32(d + 8), size - 12));
    if(!*label || !g_utf8_validate(*label, -1, NULL))
    {
      g_free(*label);
      *label = g_strdup(file);
    }
  }
  g_free(buf);
  return match;
}

// the profiles of one class in the directory, sorted by file name
static GList *_profile_list(const char *const cls)
{
  GList *files = NULL;
  char *path = _profile_path(NULL);
  GDir *dir = g_dir_open(path, 0, NULL);
  if(dir)
  {
    const char *file;
    while((file = g_dir_read_name(dir)))
    {
      const char *const ext = strrchr(file, '.');
      if(ext && (!g_ascii_strcasecmp(ext, ".icm") || !g_ascii_strcasecmp(ext, ".icc"))
         && strlen(file) < DCSLOOK_NAME_LEN
         && _profile_class(file, cls, NULL))
        files = g_list_insert_sorted(files, g_strdup(file), (GCompareFunc)g_strcmp0);
    }
    g_dir_close(dir);
  }
  g_free(path);
  return files;
}

static void _render(const dt_iop_dcslook_data_t *const d,
                    const float erimm[3],
                    float Lab[3])
{
  float v[3];
  _table_apply(&d->look, erimm, v);
  // both tables speak the same 16 bit Lab, so the values pass straight on
  _table_apply(&d->tone, v, v);
  _pcs_to_lab(v, Lab);
}

void process(dt_iop_module_t *self,
             dt_dev_pixelpipe_iop_t *piece,
             const void *const ivoid,
             void *const ovoid,
             const dt_iop_roi_t *const roi_in,
             const dt_iop_roi_t *const roi_out)
{
  if(!dt_iop_have_required_input_format(4, self, piece->colors, ivoid, ovoid, roi_in, roi_out))
    return;

  const dt_iop_dcslook_data_t *const d = piece->data;
  const dt_iop_order_iccprofile_info_t *const work = dt_ioppr_get_pipe_work_profile_info(piece->pipe);
  const float *const in = ivoid;
  float *const out = ovoid;
  const size_t pixels = (size_t)roi_out->width * roi_out->height;

  if(!d->ready || !work)
  {
    dt_iop_image_copy_by_size(out, in, roi_out->width, roi_out->height, 4);
    return;
  }

  float work_in[3][3], work_out[3][3], romm[3][3], to_camera[3][3];
  for(int i = 0; i < 3; i++)
    for(int j = 0; j < 3; j++)
    {
      work_in[i][j] = work->matrix_in[i][j] * d->gain;
      work_out[i][j] = work->matrix_out[i][j];
    }
  _mul_mat(_xyz_to_romm, work_in, romm);
  _mul_mat(d->sensor, romm, to_camera);

  DT_OMP_FOR()
  for(size_t k = 0; k < 4 * pixels; k += 4)
  {
    float camera[3], erimm[3], Lab[3], XYZ[3];
    _mul(to_camera, in + k, camera);
    for(int c = 0; c < 3; c++) erimm[c] = _erimm_encode(camera[c]);

    _render(d, erimm, Lab);
    Lab[1] -= d->tint[0];
    Lab[2] -= d->tint[1];
    _lab_to_xyz(Lab, XYZ);
    _mul(work_out, XYZ, out + k);
    out[k + 3] = in[k + 3];
  }
}

static void _data_clear(dt_iop_dcslook_data_t *d)
{
  _table_free(&d->look);
  _table_free(&d->tone);
  d->ready = FALSE;
}

void commit_params(dt_iop_module_t *self,
                   dt_iop_params_t *p1,
                   dt_dev_pixelpipe_t *pipe,
                   dt_dev_pixelpipe_iop_t *piece)
{
  const dt_iop_dcslook_params_t *const p = (dt_iop_dcslook_params_t *)p1;
  dt_iop_dcslook_data_t *d = piece->data;

  _data_clear(d);
  d->gain = exp2f(p->exposure);

  char look[DCSLOOK_NAME_LEN];
  g_strlcpy(look, p->look, sizeof(look));
  // the name comes from an edit or a style, maybe somebody else's: no way out of the directory
  if(!look[0] || strpbrk(look, "/\\:")) return;

  GList *tones = _profile_list("abst");
  if(tones
     && _table_load(look, "RGB ", &d->look)
     && _table_load(tones->data, "Lab ", &d->tone))
  {
    _sensor_load(d->sensor);

    // The stored curve turns every neutral slightly green and blue. The
    // converter's own pictures do not show it, so take out what it does to
    // the middle gray.
    const float gray[3] = { 0.5f * 65280.0f / 65535.0f, 32768.0f / 65535.0f, 32768.0f / 65535.0f };
    float v[3], Lab[3];
    _table_apply(&d->tone, gray, v);
    _pcs_to_lab(v, Lab);
    d->tint[0] = Lab[1];
    d->tint[1] = Lab[2];
    d->ready = TRUE;
  }
  else
    _data_clear(d);
  g_list_free_full(tones, g_free);
}

void init_pipe(dt_iop_module_t *self,
               dt_dev_pixelpipe_t *pipe,
               dt_dev_pixelpipe_iop_t *piece)
{
  piece->data = calloc(1, sizeof(dt_iop_dcslook_data_t));
}

void cleanup_pipe(dt_iop_module_t *self,
                  dt_dev_pixelpipe_t *pipe,
                  dt_dev_pixelpipe_iop_t *piece)
{
  if(piece->data) _data_clear(piece->data);
  free(piece->data);
  piece->data = NULL;
}

void init(dt_iop_module_t *self)
{
  dt_iop_default_init(self);
  dt_iop_dcslook_params_t *d = self->default_params;
  g_strlcpy(d->look, DCSLOOK_DEFAULT, sizeof(d->look));
  memcpy(self->params, self->default_params, self->params_size);
}

static void _look_callback(GtkWidget *widget,
                           dt_iop_module_t *self)
{
  if(darktable.gui->reset) return;
  dt_iop_dcslook_params_t *p = self->params;
  const dt_iop_dcslook_gui_data_t *const g = self->gui_data;
  const char *const file = g_list_nth_data(g->files, dt_bauhaus_combobox_get(widget));
  if(!file) return;
  memset(p->look, 0, sizeof(p->look));
  g_strlcpy(p->look, file, sizeof(p->look));
  dt_dev_add_history_item(darktable.develop, self, TRUE);
}

void gui_update(dt_iop_module_t *self)
{
  dt_iop_dcslook_gui_data_t *g = self->gui_data;
  const dt_iop_dcslook_params_t *const p = self->params;

  // read the directory again: the files may have been added since
  dt_bauhaus_combobox_clear(g->look);
  g_list_free_full(g->files, g_free);
  g->files = _profile_list("scnr");
  int pos = -1, n = 0;
  for(const GList *f = g->files; f; f = g_list_next(f), n++)
  {
    char *label = NULL;
    // every one of them is called "Kodak DCS ...", and the panel is narrow
    if(_profile_class(f->data, "scnr", &label))
      dt_bauhaus_combobox_add(g->look, label + (g_str_has_prefix(label, "Kodak DCS ") ? 10 : 0));
    else
      dt_bauhaus_combobox_add(g->look, f->data);
    g_free(label);
    if(!g_strcmp0(f->data, p->look)) pos = n;
  }
  dt_bauhaus_combobox_set(g->look, pos);
  dt_bauhaus_slider_set(g->exposure, p->exposure);

  GList *tones = _profile_list("abst");
  if(pos < 0 || !tones)
  {
    char *dir = _profile_path(NULL);
    char *text = g_strdup_printf(pos < 0 ? _("the look `%s' is not in\n%s\nthe module does nothing")
                                         : _("no tone curve profile next to `%s' in\n%s\nthe module does nothing"),
                                 p->look, dir);
    dt_iop_set_module_trouble_message(self, _("profiles missing"), text, NULL);
    g_free(text);
    g_free(dir);
  }
  else
    dt_iop_set_module_trouble_message(self, NULL, NULL, NULL);
  g_list_free_full(tones, g_free);
}

void gui_init(dt_iop_module_t *self)
{
  dt_iop_dcslook_gui_data_t *g = IOP_GUI_ALLOC(dcslook);

  self->widget = dt_gui_vbox();

  g->look = dt_bauhaus_combobox_new(self);
  dt_bauhaus_widget_set_label(g->look, NULL, N_("look"));
  gtk_widget_set_tooltip_text(g->look, _("the looks found in `kodak_dcs' in the configuration folder"));
  g_signal_connect(G_OBJECT(g->look), "value-changed", G_CALLBACK(_look_callback), self);
  dt_gui_box_add(self->widget, g->look);

  g->exposure = dt_bauhaus_slider_from_params(self, "exposure");
  dt_bauhaus_slider_set_soft_range(g->exposure, -2.0, 2.0);
  dt_bauhaus_slider_set_format(g->exposure, _(" EV"));
  gtk_widget_set_tooltip_text(g->exposure, _("light reaching the camera, before the look"));
}

void gui_cleanup(dt_iop_module_t *self)
{
  dt_iop_dcslook_gui_data_t *g = self->gui_data;
  g_list_free_full(g->files, g_free);
  g->files = NULL;
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
