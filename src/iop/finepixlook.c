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

/* Renders a picture from any camera the way the FUJIFILM FinePix S Pro
   cameras and their raw converter did.

   What that converter does to a pixel does not depend on its neighbours, so
   a look is a table from what the sensor reports to a finished color. Three
   steps stand around it:

     sensor    one 3x3 matrix: what the camera reports for a color
     table     sensor RGB to finished RGB, gamma encoded, Adobe RGB (1998)
     finish    color strength, then one tone curve for red, green and blue

   None of the tables is part of darktable. The module reads them from
   "finepix" in the user configuration directory, all of them plain text:

     *.look      "finepix-look 1" in the first line, then these words, each
                 followed by its value:
                   name    what the menu shows, to the end of the line
                   matrix  nine numbers, row by row, linear ROMM RGB to sensor
                           RGB, white balanced, 1 = a white surface
                   range   the sensor value the last node of the table stands for
                   bend    how the nodes crowd towards black, see _node()
                   size    nodes per channel
                   table   size^3 times three numbers 0..65535, red slowest
     tone.txt    optional: five curves from soft to hard, the third one is
                 the standard. A number of points, then the points of each
                 curve, 0..1. Without it the tone control does nothing. */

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

DT_MODULE_INTROSPECTION(1, dt_iop_finepixlook_params_t)

#define FINEPIX_DIR "finepix"
#define FINEPIX_MAGIC "finepix-look 1"
#define FINEPIX_NAME_LEN 128
#define FINEPIX_TONES 5
#define FINEPIX_MAX_SIZE 65
#define FINEPIX_MAX_POINTS 1025

typedef struct dt_iop_finepixlook_params_t
{
  char look[FINEPIX_NAME_LEN]; // file name of the look, without its directory
  float exposure;              // $MIN: -4.0 $MAX: 4.0 $DEFAULT: 0.0 $DESCRIPTION: "exposure"
  float tone;                  // $MIN: -2.0 $MAX: 2.0 $DEFAULT: 0.0 $DESCRIPTION: "tone"
  float color;                 // $MIN: -10.0 $MAX: 10.0 $DEFAULT: 0.0 $DESCRIPTION: "color"
} dt_iop_finepixlook_params_t;

typedef struct dt_iop_finepixlook_data_t
{
  gboolean ready;
  float gain;
  float strength;
  float sensor[3][3];
  float range, bend;
  int size;
  float *table;
  int points;
  float *tone; // the curve of this edit, or NULL
} dt_iop_finepixlook_data_t;

typedef struct dt_iop_finepixlook_gui_data_t
{
  GtkWidget *look, *exposure, *tone, *color;
  GList *files; // char *, in the order of the combobox
} dt_iop_finepixlook_gui_data_t;

static const float _xyz_to_romm[3][3] = { {  1.345887f, -0.255603f, -0.051037f },
                                          { -0.544480f,  1.508096f,  0.020477f },
                                          {  0.000000f,  0.000000f,  1.212268f } };
// linear Adobe RGB (1998) to XYZ D50
static const float _adobe_to_xyz[3][3] = { { 0.60974f, 0.20528f, 0.14919f },
                                           { 0.31111f, 0.62567f, 0.06322f },
                                           { 0.01947f, 0.06087f, 0.74457f } };

const char *name()
{
  return _("fujifilm finepix look");
}

const char *aliases()
{
  return _("digital camera|fuji|s2|s3|s5|pro|fujichrome|film simulation|emulation");
}

const char **description(dt_iop_module_t *self)
{
  return dt_iop_set_description(self, _("render the picture like a FUJIFILM FinePix S Pro camera"),
                                _("creative"),
                                _("linear, RGB, scene-referred"),
                                _("non-linear, RGB"),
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

static char *_look_path(const char *const file)
{
  char config[PATH_MAX] = { 0 };
  dt_loc_get_user_config_dir(config, sizeof(config));
  return g_build_filename(config, FINEPIX_DIR, file, NULL);
}

static gboolean _number(const char **s,
                        float *v)
{
  gchar *end = NULL;
  *v = g_ascii_strtod(*s, &end);
  if(end == *s || !dt_isfinite(*v)) return FALSE;
  *s = end;
  return TRUE;
}

// the next word of the text, and the text behind it
static gboolean _word(const char **s,
                      const char *const word)
{
  while(g_ascii_isspace(**s)) (*s)++;
  const size_t len = strlen(word);
  if(strncmp(*s, word, len) || !g_ascii_isspace((*s)[len])) return FALSE;
  *s += len;
  return TRUE;
}

static char *_line(const char **s)
{
  const char *const end = *s + strcspn(*s, "\r\n");
  char *line = g_strstrip(g_strndup(*s, end - *s));
  *s = end;
  return line;
}

/* With `d' NULL, only the name is wanted */
static gboolean _look_read(const char *const file,
                           char **label,
                           dt_iop_finepixlook_data_t *d)
{
  char *path = _look_path(file);
  gchar *text = NULL;
  const gboolean found = g_file_get_contents(path, &text, NULL, NULL);
  g_free(path);
  if(!found) return FALSE;

  const char *s = text;
  gboolean ok = g_str_has_prefix(s, FINEPIX_MAGIC);
  if(ok)
  {
    s += strlen(FINEPIX_MAGIC);
    ok = _word(&s, "name");
  }
  if(ok)
  {
    char *line = _line(&s);
    ok = g_utf8_validate(line, -1, NULL);
    if(ok && label)
      *label = line;
    else
      g_free(line);
  }

  if(ok && d)
  {
    float size = 0.0f;
    ok = _word(&s, "matrix");
    for(int k = 0; ok && k < 9; k++) ok = _number(&s, &d->sensor[k / 3][k % 3]);
    ok = ok && _word(&s, "range") && _number(&s, &d->range) && d->range > 0.0f
         && _word(&s, "bend") && _number(&s, &d->bend) && d->bend > 0.0f && d->bend < 20.0f
         && _word(&s, "size") && _number(&s, &size) && size >= 2.0f && size <= FINEPIX_MAX_SIZE
         && _word(&s, "table");
    if(ok)
    {
      d->size = size;
      const size_t total = (size_t)d->size * d->size * d->size * 3;
      d->table = dt_alloc_align_float(total);
      ok = d->table != NULL;
      for(size_t k = 0; ok && k < total; k++)
      {
        ok = _number(&s, &d->table[k]);
        d->table[k] = CLAMPF(d->table[k] / 65535.0f, 0.0f, 1.0f);
      }
    }
  }
  g_free(text);
  return ok;
}

// the curve between the two measured ones next to `tone', -2 soft to 2 hard
static void _tone_load(const float tone,
                       dt_iop_finepixlook_data_t *d)
{
  if(tone == 0.0f) return;
  char *path = _look_path("tone.txt");
  gchar *text = NULL;
  if(g_file_get_contents(path, &text, NULL, NULL))
  {
    const char *s = text;
    float count = 0.0f;
    if(_number(&s, &count) && count >= 2.0f && count <= FINEPIX_MAX_POINTS)
    {
      const int n = count;
      const float pos = CLAMPF(tone + 2.0f, 0.0f, FINEPIX_TONES - 1.0f);
      const int below = MIN((int)pos, FINEPIX_TONES - 2);
      const float f = pos - below;
      gboolean ok = TRUE;
      d->tone = dt_calloc_align_float(n);
      for(int t = 0; d->tone && ok && t < FINEPIX_TONES; t++)
        for(int k = 0; ok && k < n; k++)
        {
          float v = 0.0f;
          ok = _number(&s, &v);
          if(t == below) d->tone[k] += (1.0f - f) * v;
          if(t == below + 1) d->tone[k] += f * v;
        }
      if(ok && d->tone)
        d->points = n;
      else
      {
        dt_free_align(d->tone);
        d->tone = NULL;
      }
    }
    if(!d->tone) dt_print(DT_DEBUG_ALWAYS, "[finepixlook] cannot use `%s'", path);
  }
  g_free(text);
  g_free(path);
}

static GList *_look_list(void)
{
  GList *files = NULL;
  char *path = _look_path(NULL);
  GDir *dir = g_dir_open(path, 0, NULL);
  if(dir)
  {
    const char *file;
    while((file = g_dir_read_name(dir)))
    {
      const char *const ext = strrchr(file, '.');
      if(ext && !g_ascii_strcasecmp(ext, ".look") && strlen(file) < FINEPIX_NAME_LEN
         && _look_read(file, NULL, NULL))
        files = g_list_insert_sorted(files, g_strdup(file), (GCompareFunc)g_strcmp0);
    }
    g_dir_close(dir);
  }
  g_free(path);
  return files;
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

// where a sensor value lies in the table, 0..1: value = range * (e^(bend x) - 1) / (e^bend - 1)
static inline float _node(const float v,
                          const float scale,
                          const float bend)
{
  return CLAMPF(log1pf(MAX(v, 0.0f) * scale) / bend, 0.0f, 1.0f);
}

// tetrahedral interpolation: what is neutral in the table stays neutral between its nodes
static inline void _table_apply(const float *const table,
                                const int size,
                                const float in[3],
                                float out[3])
{
  const int stride[3] = { 3 * size * size, 3 * size, 3 };
  float f[3];
  int base = 0;
  for(int c = 0; c < 3; c++)
  {
    const float pos = in[c] * (size - 1);
    const int i = MIN((int)pos, size - 2);
    f[c] = pos - i;
    base += i * stride[c];
  }

  // walk from the lower corner to the upper one, along the largest fraction first
  int first = 0, second = 1, third = 2;
  if(f[first] < f[second]) { const int s = first; first = second; second = s; }
  if(f[second] < f[third]) { const int s = second; second = third; third = s; }
  if(f[first] < f[second]) { const int s = first; first = second; second = s; }

  const float *const p0 = table + base;
  const float *const p1 = p0 + stride[first];
  const float *const p2 = p1 + stride[second];
  const float *const p3 = p2 + stride[third];
  for(int c = 0; c < 3; c++)
    out[c] = (1.0f - f[first]) * p0[c] + (f[first] - f[second]) * p1[c]
             + (f[second] - f[third]) * p2[c] + f[third] * p3[c];
}

static inline float _curve(const float *const curve,
                           const int n,
                           const float x)
{
  const float pos = CLAMPF(x, 0.0f, 1.0f) * (n - 1);
  const int i = MIN((int)pos, n - 2);
  return curve[i] + (pos - i) * (curve[i + 1] - curve[i]);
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

  const dt_iop_finepixlook_data_t *const d = piece->data;
  const dt_iop_order_iccprofile_info_t *const work = dt_ioppr_get_pipe_work_profile_info(piece->pipe);
  const float *const in = ivoid;
  float *const out = ovoid;
  const size_t pixels = (size_t)roi_out->width * roi_out->height;

  if(!d->ready || !work)
  {
    dt_iop_image_copy_by_size(out, in, roi_out->width, roi_out->height, 4);
    return;
  }

  float work_in[3][3], work_out[3][3], romm[3][3], to_sensor[3][3], from_adobe[3][3];
  for(int i = 0; i < 3; i++)
    for(int j = 0; j < 3; j++)
    {
      work_in[i][j] = work->matrix_in[i][j] * d->gain;
      work_out[i][j] = work->matrix_out[i][j];
    }
  _mul_mat(_xyz_to_romm, work_in, romm);
  _mul_mat(d->sensor, romm, to_sensor);
  _mul_mat(work_out, _adobe_to_xyz, from_adobe);

  const float bend = d->bend;
  const float scale = expm1f(bend) / d->range;
  const float strength = d->strength;

  DT_OMP_FOR()
  for(size_t k = 0; k < 4 * pixels; k += 4)
  {
    float v[3], rgb[3];
    _mul(to_sensor, in + k, v);
    for(int c = 0; c < 3; c++) v[c] = _node(v[c], scale, bend);
    _table_apply(d->table, d->size, v, rgb);

    const float luma = 0.299f * rgb[0] + 0.587f * rgb[1] + 0.114f * rgb[2];
    for(int c = 0; c < 3; c++)
    {
      float x = CLAMPF(luma + strength * (rgb[c] - luma), 0.0f, 1.0f);
      if(d->tone) x = _curve(d->tone, d->points, x);
      rgb[c] = powf(x, 563.0f / 256.0f);
    }
    _mul(from_adobe, rgb, out + k);
    out[k + 3] = in[k + 3];
  }
}

static void _data_clear(dt_iop_finepixlook_data_t *d)
{
  dt_free_align(d->table);
  dt_free_align(d->tone);
  memset(d, 0, sizeof(*d));
}

void commit_params(dt_iop_module_t *self,
                   dt_iop_params_t *p1,
                   dt_dev_pixelpipe_t *pipe,
                   dt_dev_pixelpipe_iop_t *piece)
{
  const dt_iop_finepixlook_params_t *const p = (dt_iop_finepixlook_params_t *)p1;
  dt_iop_finepixlook_data_t *d = piece->data;

  _data_clear(d);

  char look[FINEPIX_NAME_LEN];
  g_strlcpy(look, p->look, sizeof(look));
  // the name comes from an edit or a style, maybe somebody else's: no way out of the directory
  if(!look[0] || strpbrk(look, "/\\:")) return;

  if(_look_read(look, NULL, d))
  {
    d->gain = exp2f(p->exposure);
    d->strength = 1.0f + 0.05f * p->color; // one step of the camera's setting is 5 percent
    _tone_load(p->tone, d);
    d->ready = TRUE;
  }
  else
    _data_clear(d);
}

void init_pipe(dt_iop_module_t *self,
               dt_dev_pixelpipe_t *pipe,
               dt_dev_pixelpipe_iop_t *piece)
{
  piece->data = calloc(1, sizeof(dt_iop_finepixlook_data_t));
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
  // the first look there is; an edit keeps the name, so a later file changes nothing
  GList *files = _look_list();
  dt_iop_finepixlook_params_t *d = self->default_params;
  if(files) g_strlcpy(d->look, files->data, sizeof(d->look));
  g_list_free_full(files, g_free);
  memcpy(self->params, self->default_params, self->params_size);
}

static void _look_callback(GtkWidget *widget,
                           dt_iop_module_t *self)
{
  if(darktable.gui->reset) return;
  dt_iop_finepixlook_params_t *p = self->params;
  const dt_iop_finepixlook_gui_data_t *const g = self->gui_data;
  const char *const file = g_list_nth_data(g->files, dt_bauhaus_combobox_get(widget));
  if(!file) return;
  memset(p->look, 0, sizeof(p->look));
  g_strlcpy(p->look, file, sizeof(p->look));
  dt_iop_set_module_trouble_message(self, NULL, NULL, NULL);
  dt_dev_add_history_item(darktable.develop, self, TRUE);
}

void gui_update(dt_iop_module_t *self)
{
  dt_iop_finepixlook_gui_data_t *g = self->gui_data;
  const dt_iop_finepixlook_params_t *const p = self->params;

  // read the directory again: the files may have been added since
  dt_bauhaus_combobox_clear(g->look);
  g_list_free_full(g->files, g_free);
  g->files = _look_list();
  int pos = -1, n = 0;
  for(const GList *f = g->files; f; f = g_list_next(f), n++)
  {
    char *label = NULL;
    dt_bauhaus_combobox_add(g->look, _look_read(f->data, &label, NULL) ? label : f->data);
    g_free(label);
    if(!g_strcmp0(f->data, p->look)) pos = n;
  }
  dt_bauhaus_combobox_set(g->look, pos);
  dt_bauhaus_slider_set(g->exposure, p->exposure);
  dt_bauhaus_slider_set(g->tone, p->tone);
  dt_bauhaus_slider_set(g->color, p->color);

  if(pos < 0)
  {
    char *dir = _look_path(NULL);
    char *text = g_strdup_printf(_("the look `%s' is not in\n%s\nthe module does nothing"), p->look, dir);
    dt_iop_set_module_trouble_message(self, _("look missing"), text, NULL);
    g_free(text);
    g_free(dir);
  }
  else
    dt_iop_set_module_trouble_message(self, NULL, NULL, NULL);
}

void gui_init(dt_iop_module_t *self)
{
  dt_iop_finepixlook_gui_data_t *g = IOP_GUI_ALLOC(finepixlook);

  self->widget = dt_gui_vbox();

  g->look = dt_bauhaus_combobox_new(self);
  dt_bauhaus_widget_set_label(g->look, NULL, N_("look"));
  gtk_widget_set_tooltip_text(g->look, _("the looks found in `finepix' in the configuration folder"));
  g_signal_connect(G_OBJECT(g->look), "value-changed", G_CALLBACK(_look_callback), self);
  dt_gui_box_add(self->widget, g->look);

  g->exposure = dt_bauhaus_slider_from_params(self, "exposure");
  dt_bauhaus_slider_set_soft_range(g->exposure, -2.0, 2.0);
  dt_bauhaus_slider_set_format(g->exposure, _(" EV"));
  gtk_widget_set_tooltip_text(g->exposure, _("light reaching the camera, before the look"));

  g->tone = dt_bauhaus_slider_from_params(self, "tone");
  gtk_widget_set_tooltip_text(g->tone, _("contrast of the finished picture\n"
                                         "-2 original, -1 medium soft, 0 standard, 1 medium hard, 2 hard"));

  g->color = dt_bauhaus_slider_from_params(self, "color");
  dt_bauhaus_slider_set_soft_range(g->color, -2.0, 2.0);
  gtk_widget_set_tooltip_text(g->color, _("strength of the colors, 5% a step\n"
                                          "the camera goes from -2 to 2"));
}

void gui_cleanup(dt_iop_module_t *self)
{
  dt_iop_finepixlook_gui_data_t *g = self->gui_data;
  g_list_free_full(g->files, g_free);
  g->files = NULL;
}

// clang-format off
// modelines: These editor modelines have been set for all relevant files by tools/update_modelines.py
// vim: shiftwidth=2 expandtab tabstop=2 cindent
// kate: tab-indents: off; indent-width 2; replace-tabs on; indent-mode cstyle; remove-trailing-spaces modified;
// clang-format on
