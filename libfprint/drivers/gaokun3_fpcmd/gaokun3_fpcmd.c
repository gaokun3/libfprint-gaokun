/* SPDX-License-Identifier: LGPL-2.1-or-later
 *
 * Huawei Gaokun3 Goodix GDIX5125 and FocalTech FTE7001 driver.
 * Both use the QSEECom transport and the portable gaokun3 matcher.
 */

#define FP_COMPONENT "gaokun3_fpcmd"

#include "drivers_api.h"

#include <errno.h>
#include <fcntl.h>
#include <linux/gpio.h>
#include <math.h>
#include <string.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include "gaokun3_fpcmd.h"
#include "gaokun3-matcher.h"
#include "focaltech.h"

#define GX_WIDTH GAOKUN3_FPCMD_GOODIX_WIDTH
#define GX_HEIGHT GAOKUN3_FPCMD_GOODIX_HEIGHT
#define GX_PIXELS (GX_WIDTH * GX_HEIGHT)
#define GX_IMAGE_BYTES (GX_PIXELS * 2)

#define GX_MIN_RIDGE_RMS 20.0
#define GX_GAIN 50.0
#define GX_MATCH_SCORE 37.0

/* Android HAL (Core.h) takes 16 frames per finger and rejects a frame that
 * repeats an already taken spot, which is what makes the user move the finger
 * across the sensor; 16 spread placements also cover edge/side presses. */
#define GX_ENROLL_STAGES 16
#define GX_FRAMES_PER_STAGE 3
#define GX_ENROLL_COVERAGE 0.6f
#define GX_REPEAT_SCORE 60.0f
#define GX_VERIFY_WINDOW_MS 3000
#define GX_FINGER_TIMEOUT_MS 30000

#define GX_DEFAULT_DEVICE "/dev/gaokun3_fpcmd"

typedef enum {
  GX_IDLE,
  GX_ENROLL_WAIT,
  GX_ENROLL_CAPTURE,
  GX_ENROLL_LIFT,
  GX_VERIFY_WAIT,
  GX_VERIFY_CAPTURE,
} GxPhase;

struct _FpDeviceGaokun3Fpcmd
{
  FpDevice parent;

  int fd;
  int gpio_fd;
  gboolean focaltech;
  gboolean bore_abi;
  gboolean needs_rearm;
  guint retries;
  uint16_t *base;
  gboolean base_ok;

  GxPhase phase;
  FpPrint *print;
  int stage;
  int captured;
  gint64 deadline;

  Gaokun3FeatureSet *templates;
  guint n_templates;
  float best_score;

  Gaokun3FeatureSet *enroll_sets;
  guint n_enroll;

  uint16_t *raw;
  gboolean tick_pending;
};

typedef struct _FpDeviceGaokun3Fpcmd FpDeviceGaokun3Fpcmd;
typedef struct _FpDeviceGaokun3FpcmdClass FpDeviceGaokun3FpcmdClass;

struct _FpDeviceGaokun3FpcmdClass
{
  FpDeviceClass parent_class;
};

GType fpi_device_gaokun3_fpcmd_get_type (void);

G_DEFINE_TYPE (FpDeviceGaokun3Fpcmd, fpi_device_gaokun3_fpcmd, FP_TYPE_DEVICE)

#define FPI_DEVICE_GAOKUN3_FPCMD(obj) \
  (G_TYPE_CHECK_INSTANCE_CAST ((obj), fpi_device_gaokun3_fpcmd_get_type (), \
                               FpDeviceGaokun3Fpcmd))
#define FPI_DEVICE_GAOKUN3_FPCMD_CLASS(klass) \
  (G_TYPE_CHECK_CLASS_CAST ((klass), fpi_device_gaokun3_fpcmd_get_type (), \
                            FpDeviceGaokun3FpcmdClass))

/* ------------------------------------------------------------------ */
/* Transport                                                          */

static gboolean
gx_capture_raw (FpDeviceGaokun3Fpcmd *self, uint16_t *out)
{
  struct gaokun3_fpcmd_capture cap = {
    .image_bytes = GX_IMAGE_BYTES,
    .reserved = 0,
    .user_ptr = (guint64) (guintptr) out,
  };

  return ioctl (self->fd, GAOKUN3_FPCMD_IOC_CAPTURE, &cap) == 0;
}

static int
gx_finger_status (FpDeviceGaokun3Fpcmd *self)
{
  guint8 status = 0;

  if (ioctl (self->fd, GAOKUN3_FPCMD_IOC_GET_FINGER_STATUS, &status) < 0)
    return -1;
  return status;
}

static int
open_tlmm (void)
{
  struct gpiochip_info info;
  int chip;
  const gchar *chip_path = g_getenv ("FP_GAOKUN3_GPIOCHIP");

  if (!chip_path || !*chip_path)
    chip_path = "/dev/gpiochip4";
  chip = open (chip_path, O_RDONLY | O_CLOEXEC);
  if (chip < 0)
    return -1;
  memset (&info, 0, sizeof (info));
  if (ioctl (chip, GPIO_GET_CHIPINFO_IOCTL, &info) < 0 ||
      strcmp (info.label, "f100000.pinctrl") || info.lines != 230)
    {
      close (chip);
      errno = ENODEV;
      return -1;
    }

  return chip;
}

/* ACPI SPBA _HID samples TLMM 61/62 as 0/1 for FTE7001, 1/0 for GDIX5125.
 * Request both straps together without changing their bias or direction. */
static gboolean
detect_sensor (FpDeviceGaokun3Fpcmd *self)
{
  struct gpio_v2_line_request req = {
    .offsets = { 61, 62 },
    .num_lines = 2,
    .consumer = "fprintd-gaokun3",
  };
  struct gpio_v2_line_values values = { .mask = 3 };
  int chip = open_tlmm ();
  int ret;

  if (chip < 0)
    return FALSE;
  ret = ioctl (chip, GPIO_V2_GET_LINE_IOCTL, &req);
  close (chip);
  if (ret < 0)
    return FALSE;
  ret = ioctl (req.fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &values);
  close (req.fd);
  if (ret < 0)
    return FALSE;
  if (values.bits != 1 && values.bits != 2)
    {
      errno = ENODEV;
      return FALSE;
    }
  self->focaltech = values.bits == 2;
  return TRUE;
}

/* Android HAL pulses TLMM GPIO185 (gpiochip4, f100000.pinctrl line 185)
 * after LOAD and before INIT: high 10 ms, low, then hold low all session. */
static int
gx_gpio_reset (void)
{
  struct gpio_v2_line_request req;
  struct gpio_v2_line_values values;
  int chip = open_tlmm ();
  int fd;

  if (chip < 0)
    return -1;

  memset (&req, 0, sizeof (req));
  req.offsets[0] = 185;
  req.num_lines = 1;
  g_strlcpy (req.consumer, "fprintd-gaokun3", sizeof (req.consumer));
  req.config.flags = GPIO_V2_LINE_FLAG_OUTPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_UP;
  req.config.num_attrs = 1;
  req.config.attrs[0].attr.id = GPIO_V2_LINE_ATTR_ID_OUTPUT_VALUES;
  req.config.attrs[0].attr.values = 1;
  req.config.attrs[0].mask = 1;
  if (ioctl (chip, GPIO_V2_GET_LINE_IOCTL, &req) < 0)
    {
      close (chip);
      return -1;
    }
  close (chip);
  fd = req.fd;

  memset (&values, 0, sizeof (values));
  values.mask = 1;
  if (ioctl (fd, GPIO_V2_LINE_GET_VALUES_IOCTL, &values) < 0 ||
      (values.bits & 1) != 1)
    goto fail;
  g_usleep (10000);
  values.bits = 0;
  if (ioctl (fd, GPIO_V2_LINE_SET_VALUES_IOCTL, &values) < 0)
    goto fail;
  g_usleep (400000);
  return fd;

fail:
  close (fd);
  return -1;
}

static void
gx_gpio_release (int fd)
{
  struct gpio_v2_line_config cfg;

  if (fd < 0)
    return;
  memset (&cfg, 0, sizeof (cfg));
  cfg.flags = GPIO_V2_LINE_FLAG_INPUT | GPIO_V2_LINE_FLAG_BIAS_PULL_DOWN;
  ioctl (fd, GPIO_V2_LINE_SET_CONFIG_IOCTL, &cfg);
  close (fd);
}

/* ------------------------------------------------------------------ */
/* Decode (port of Core.cpp decodeGoodix / goodixHighPass)            */

static gboolean
gx_in_range (const uint16_t *v)
{
  for (size_t i = 0; i < GX_PIXELS; i++)
    if (v[i] > 4095)
      return FALSE;
  return TRUE;
}

static double
gx_highpass (const uint16_t *raw, const uint16_t *base, double *hp)
{
  const int w = GX_WIDTH, h = GX_HEIGHT, box = 3;
  double *d = g_new (double, GX_PIXELS);
  double sum2 = 0.0;

  for (size_t i = 0; i < GX_PIXELS; i++)
    d[i] = (double) base[i] - (raw ? raw[i] : 0);
  for (int y = 0; y < h; y++)
    for (int x = 0; x < w; x++)
      {
        double sum = 0.0;
        int n = 0;
        int y0 = MAX (0, y - box), y1 = MIN (h - 1, y + box);
        int x0 = MAX (0, x - box), x1 = MIN (w - 1, x + box);

        for (int yy = y0; yy <= y1; yy++)
          for (int xx = x0; xx <= x1; xx++)
            {
              sum += d[(size_t) yy * w + xx];
              n++;
            }
        double v = d[(size_t) y * w + x] - sum / n;
        hp[(size_t) y * w + x] = v;
        sum2 += v * v;
      }
  g_free (d);
  return sqrt (sum2 / GX_PIXELS);
}

static gboolean
gx_decode (const uint16_t *raw, const uint16_t *base, Gaokun3Frame *frame)
{
  g_autofree double *hp = g_new (double, GX_PIXELS);
  g_autofree double *pattern = g_new (double, GX_PIXELS);
  double rms;

  if (!gx_in_range (raw) || !gx_in_range (base))
    return FALSE;
  rms = gx_highpass (raw, base, hp);
  if (rms < GX_MIN_RIDGE_RMS)
    return FALSE;

  if (gx_highpass (NULL, base, pattern) > 1.0)
    {
      double dot = 0.0, norm = 0.0;

      for (size_t i = 0; i < GX_PIXELS; i++)
        {
          dot += hp[i] * pattern[i];
          norm += pattern[i] * pattern[i];
        }
      if (dot > 0)
        {
          double share = MIN (0.5, dot / norm);
          double sum2 = 0.0;

          for (size_t i = 0; i < GX_PIXELS; i++)
            {
              hp[i] -= share * pattern[i];
              sum2 += hp[i] * hp[i];
            }
          rms = sqrt (sum2 / GX_PIXELS);
          if (rms < GX_MIN_RIDGE_RMS)
            return FALSE;
        }
    }

  memset (frame, 0, sizeof (*frame));
  frame->width = GX_WIDTH;
  frame->height = GX_HEIGHT;
  for (size_t i = 0; i < GX_PIXELS; i++)
    {
      double v = 128.0 + hp[i] * GX_GAIN / rms + 0.5;

      frame->pixels[i] = v < 0 ? 0 : v > 255 ? 255 : (uint8_t) v;
    }
  return gaokun3_quality_check (frame, NULL, NULL);
}

/* ------------------------------------------------------------------ */
/* Print storage: an array of decoded 8-bit frames                    */

static GVariant *
gx_print_get_frames (FpPrint *print)
{
  GVariant *v = NULL;

  g_object_get (print, "fpi-data", &v, NULL);
  return v;
}

/* Append one decoded frame to the print's template list. */
static gboolean
gx_print_append_frame (FpPrint *print, const Gaokun3Frame *frame)
{
  GVariantBuilder builder = G_VARIANT_BUILDER_INIT (G_VARIANT_TYPE ("aay"));
  g_autoptr(GVariant) old = gx_print_get_frames (print);
  guint n = old ? g_variant_n_children (old) : 0;

  for (guint i = 0; i < n; i++)
    {
      GVariant *child = g_variant_get_child_value (old, i);

      g_variant_builder_add_value (&builder, child);
      g_variant_unref (child);
    }
  g_variant_builder_add_value (&builder,
                               g_variant_new_fixed_array (G_VARIANT_TYPE_BYTE,
                                                          frame->pixels,
                                                          frame->width * frame->height, 1));
  g_object_set (print, "fpi-data", g_variant_builder_end (&builder), NULL);
  return TRUE;
}

/* Decode all stored frames into feature sets. */
static guint
gx_print_load_templates (FpPrint *print, gboolean focaltech, Gaokun3FeatureSet **out)
{
  g_autoptr(GVariant) frames = gx_print_get_frames (print);
  guint width = focaltech ? FT_WIDTH : GX_WIDTH;
  guint height = focaltech ? FT_HEIGHT : GX_HEIGHT;
  guint n = frames && g_variant_is_of_type (frames, G_VARIANT_TYPE ("aay")) ?
            g_variant_n_children (frames) : 0;
  Gaokun3FeatureSet *sets = g_new0 (Gaokun3FeatureSet, MAX (n, 1));
  guint used = 0;

  for (guint i = 0; i < n; i++)
    {
      GVariant *child = g_variant_get_child_value (frames, i);
      gsize len = 0;
      const guint8 *data = g_variant_get_fixed_array (child, &len, 1);

      if (len == width * height)
        {
          Gaokun3Frame frame = {
            .width = width,
            .height = height,
          };

          memcpy (frame.pixels, data, len);
          sets[used] = gaokun3_feature_extract (&frame);
          if (sets[used].n_feats > 0)
            used++;
          else
            gaokun3_feature_set_free (&sets[used]);
        }
      g_variant_unref (child);
    }
  *out = sets;
  return used;
}

/* ------------------------------------------------------------------ */
/* Finger status reporting                                            */

static void
gx_report_waiting (FpDevice *dev)
{
  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NEEDED,
                                           FP_FINGER_STATUS_PRESENT |
                                           FP_FINGER_STATUS_NONE);
}

static void
gx_report_present (FpDevice *dev)
{
  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_PRESENT,
                                           FP_FINGER_STATUS_NEEDED |
                                           FP_FINGER_STATUS_NONE);
}

static void
gx_report_absent (FpDevice *dev)
{
  fpi_device_report_finger_status_changes (dev, FP_FINGER_STATUS_NONE,
                                           FP_FINGER_STATUS_PRESENT |
                                           FP_FINGER_STATUS_NEEDED);
}

static GError *
gx_cancelled_error (FpDevice *dev)
{
  GError *error = NULL;

  if (g_cancellable_set_error_if_cancelled (fpi_device_get_cancellable (dev),
                                            &error))
    return error;
  return g_error_new_literal (G_IO_ERROR, G_IO_ERROR_CANCELLED, "Cancelled");
}

static gboolean
gx_is_cancelled (FpDevice *dev)
{
  return fpi_device_action_is_cancelled (dev);
}

/* ------------------------------------------------------------------ */
/* Baseline                                                           */

/* Mirror of Core.cpp goodixBaseUsable(): two frames in the same state differ
 * by noise only; otherwise the brighter one is the frame without a finger. */
static gboolean
gx_base_usable (const uint16_t *candidate, const uint16_t *current)
{
  g_autofree double *hp = g_new (double, GX_PIXELS);
  uint64_t csum = 0, bsum = 0;

  if (!gx_in_range (candidate))
    return FALSE;
  if (!current || !gx_in_range (current))
    return TRUE;
  if (gx_highpass (candidate, current, hp) < GX_MIN_RIDGE_RMS)
    return TRUE;
  for (size_t i = 0; i < GX_PIXELS; i++)
    {
      csum += candidate[i];
      bsum += current[i];
    }
  return csum > bsum;
}

/* Capture a no-finger baseline.  Returns TRUE when the sensor is clear and
 * the captured frame is in range. */
static gboolean
gx_refresh_base (FpDeviceGaokun3Fpcmd *self)
{
  uint16_t *raw = g_new (uint16_t, GX_PIXELS);

  if (gx_finger_status (self) != 0 || !gx_capture_raw (self, raw) ||
      !gx_base_usable (raw, self->base_ok ? self->base : NULL))
    {
      g_free (raw);
      return FALSE;
    }
  memcpy (self->base, raw, GX_IMAGE_BYTES);
  self->base_ok = TRUE;
  g_free (raw);
  return TRUE;
}

/* ------------------------------------------------------------------ */
/* State machine                                                      */

static void gx_tick (FpDeviceGaokun3Fpcmd *self);

static void
gx_schedule (FpDeviceGaokun3Fpcmd *self, guint ms)
{
  if (self->tick_pending)
    return;
  self->tick_pending = TRUE;
  fpi_device_add_timeout (FP_DEVICE (self), ms,
                          (FpTimeoutFunc) gx_tick, self, NULL);
}

static void
gx_free_enroll_sets (FpDeviceGaokun3Fpcmd *self)
{
  for (guint i = 0; i < self->n_enroll; i++)
    gaokun3_feature_set_free (&self->enroll_sets[i]);
  g_clear_pointer (&self->enroll_sets, g_free);
  self->n_enroll = 0;
}

static void
gx_enroll_finish (FpDeviceGaokun3Fpcmd *self, GError *error)
{
  FpDevice *dev = FP_DEVICE (self);

  self->tick_pending = FALSE;
  self->phase = GX_IDLE;
  gx_report_absent (dev);
  if (self->print)
    {
      if (!error)
        fpi_device_enroll_complete (dev, g_object_ref (self->print), NULL);
      else
        fpi_device_enroll_complete (dev, NULL, error);
      g_clear_object (&self->print);
    }
  else
    {
      fpi_device_enroll_complete (dev, NULL,
                                  error ? error :
                                  fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                            "enroll aborted"));
    }
  gx_free_enroll_sets (self);
}

static void
gx_verify_finish (FpDeviceGaokun3Fpcmd *self, FpiMatchResult result,
                  GError *error)
{
  FpDevice *dev = FP_DEVICE (self);

  self->tick_pending = FALSE;
  self->phase = GX_IDLE;
  gx_report_absent (dev);
  if (error && error->domain != FP_DEVICE_RETRY)
    fpi_device_verify_complete (dev, error);
  else
    {
      fpi_device_verify_report (dev, result, NULL, error);
      fpi_device_verify_complete (dev, NULL);
    }
  for (guint i = 0; i < self->n_templates; i++)
    gaokun3_feature_set_free (&self->templates[i]);
  g_clear_pointer (&self->templates, g_free);
  self->n_templates = 0;
}

static gboolean
match_frame (FpDeviceGaokun3Fpcmd *self, const Gaokun3Frame *frame)
{
  Gaokun3FeatureSet probe;
  float score = 0.0f;

  probe = gaokun3_feature_extract (frame);
  if (probe.n_feats == 0)
    {
      gaokun3_feature_set_free (&probe);
      return FALSE;
    }
  for (guint i = 0; i < self->n_templates; i++)
    {
      float s = gaokun3_match_score (&probe, &self->templates[i]);

      if (s > score)
        score = s;
    }
  gaokun3_feature_set_free (&probe);
  if (score > self->best_score)
    self->best_score = score;
  return TRUE;
}

/* FTE7001 status means an image is ready, not that the finger is still
 * down. Consume it once, then rearm after a debounce interval. */
static void
ft_tick (FpDeviceGaokun3Fpcmd *self)
{
  FpDevice *dev = FP_DEVICE (self);
  gboolean enroll = self->phase == GX_ENROLL_WAIT;
  Gaokun3Frame frame = { 0 };
  const char *operation;
  GError *error;
  int status;

  if (self->needs_rearm)
    {
      operation = self->bore_abi ? "WAKE" : "INIT";
      if (ioctl (self->fd, self->bore_abi ? GAOKUN3_FPCMD_IOC_WAKE :
                 GAOKUN3_FPCMD_IOC_INIT) < 0)
        goto retry;
      self->needs_rearm = FALSE;
      self->retries = 0;
      gx_report_waiting (dev);
    }

  operation = "GET_FINGER_STATUS";
  status = gx_finger_status (self);
  if (status < 0)
    goto retry;
  self->retries = 0;
  if (!status)
    {
      if (!enroll && g_get_monotonic_time () >= self->deadline)
        {
          gx_verify_finish (self, FPI_MATCH_FAIL, NULL);
          return;
        }
      gx_schedule (self, 30);
      return;
    }

  gx_report_present (dev);
  self->needs_rearm = TRUE;
  if (!ft_capture (self->fd, self->bore_abi, &frame))
    {
      operation = "CAPTURE";
      if (errno != ENODATA)
        goto fail;
      goto poor_quality;
    }

  if (!enroll)
    {
      if (!match_frame (self, &frame))
        goto poor_quality;
      gx_verify_finish (self, self->best_score >= GX_MATCH_SCORE ?
                        FPI_MATCH_SUCCESS : FPI_MATCH_FAIL, NULL);
      return;
    }

  Gaokun3FeatureSet features = gaokun3_feature_extract (&frame);
  gboolean usable = features.n_feats > 0;

  gaokun3_feature_set_free (&features);
  if (!usable)
    goto poor_quality;

  gx_print_append_frame (self->print, &frame);
  gx_report_absent (dev);
  self->stage++;
  fpi_device_enroll_progress (dev, self->stage, NULL, NULL);
  if (self->stage == FT_ENROLL_STAGES)
    gx_enroll_finish (self, NULL);
  else
    gx_schedule (self, 350);
  return;

poor_quality:
  error = fpi_device_retry_new (FP_DEVICE_RETRY_GENERAL);
  if (enroll)
    {
      gx_report_absent (dev);
      fpi_device_enroll_progress (dev, self->stage, NULL, error);
      gx_schedule (self, 350);
    }
  else
    gx_verify_finish (self, FPI_MATCH_ERROR, error);
  return;

retry:
  /* Older firmware can return a malformed status during rearm. Keep
   * cancellation responsive and never replay a CAPTURE. */
  if ((errno == EPROTO || errno == EBADMSG) && ++self->retries < 5)
    {
      gx_schedule (self, 40);
      return;
    }
fail:
  error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO, "%s: %s",
                                    operation, strerror (errno));
  if (enroll)
    gx_enroll_finish (self, error);
  else
    gx_verify_finish (self, FPI_MATCH_ERROR, error);
}

static void
gx_tick (FpDeviceGaokun3Fpcmd *self)
{
  FpDevice *dev = FP_DEVICE (self);
  int status;

  self->tick_pending = FALSE;

  if (self->phase == GX_IDLE)
    return;

  if (gx_is_cancelled (dev))
    {
      GError *error = gx_cancelled_error (dev);

      if (self->phase == GX_ENROLL_WAIT || self->phase == GX_ENROLL_CAPTURE ||
          self->phase == GX_ENROLL_LIFT)
        gx_enroll_finish (self, error);
      else
        gx_verify_finish (self, FPI_MATCH_ERROR, error);
      return;
    }

  if (self->focaltech)
    {
      ft_tick (self);
      return;
    }

  status = gx_finger_status (self);
  if (status < 0)
    {
      GError *error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                "GET_FINGER_STATUS: %s",
                                                strerror (errno));

      if (self->phase == GX_ENROLL_WAIT || self->phase == GX_ENROLL_CAPTURE ||
          self->phase == GX_ENROLL_LIFT)
        gx_enroll_finish (self, error);
      else
        gx_verify_finish (self, FPI_MATCH_ERROR, error);
      return;
    }

  /* The device may have been opened with a finger already on the sensor, so
   * open's best-effort baseline failed.  Acquire it lazily here: while the
   * baseline is missing, do not capture enrollment/verify frames, just wait
   * for the sensor to become clear (the finger to lift). */
  if (!self->base_ok &&
      (self->phase == GX_ENROLL_WAIT || self->phase == GX_ENROLL_CAPTURE ||
       self->phase == GX_VERIFY_WAIT || self->phase == GX_VERIFY_CAPTURE))
    {
      if (!gx_refresh_base (self))
        {
          if (self->phase == GX_VERIFY_WAIT &&
              g_get_monotonic_time () > self->deadline)
            {
              gx_verify_finish (self, FPI_MATCH_FAIL, NULL);
              return;
            }
          gx_schedule (self, 50);
          return;
        }
    }

  switch (self->phase)
    {
    case GX_IDLE:
      break;

    case GX_ENROLL_WAIT:
      if (g_get_monotonic_time () > self->deadline)
        {
          g_autoptr(GError) retry =
            fpi_device_retry_new_msg (FP_DEVICE_RETRY_GENERAL, "no finger");
          fpi_device_enroll_progress (dev, self->stage, NULL,
                                      g_steal_pointer (&retry));
          self->deadline = g_get_monotonic_time () +
                           (gint64) GX_FINGER_TIMEOUT_MS * 1000;
        }
      if (status == 1)
        {
          gx_report_present (dev);
          self->captured = 0;
          self->phase = GX_ENROLL_CAPTURE;
          gx_schedule (self, 20);
        }
      else
        {
          gx_schedule (self, 50);
        }
      break;

    case GX_ENROLL_CAPTURE:
      {
        Gaokun3Frame frame;
        gboolean usable = FALSE;
        gboolean accepted = FALSE;

        /* Up to GX_FRAMES_PER_STAGE attempts may be needed just to get a
         * decodable, well-covered frame out of the sensor.  The repetition
         * decision, however, is made once per touch (Android latches after
         * every enroll frame), so a repeated spot waits for the next press
         * instead of hammering the same placement. */
        if (gx_capture_raw (self, self->raw) &&
            gx_decode (self->raw, self->base, &frame))
          {
            float coverage = 0.0f;

            if (gaokun3_quality_check (&frame, &coverage, NULL) &&
                coverage >= GX_ENROLL_COVERAGE)
              {
                Gaokun3FeatureSet feat = gaokun3_feature_extract (&frame);

                if (feat.n_feats > 0)
                  {
                    float repeat = 0.0f;

                    usable = TRUE;
                    for (guint i = 0; i < self->n_enroll; i++)
                      {
                        float s = gaokun3_match_score (&feat,
                                                       &self->enroll_sets[i]);

                        if (s > repeat)
                          repeat = s;
                      }
                    /* Android's checkEnrollFrame(): take the frame only if it
                     * does not repeat a frame already taken, which is what
                     * makes the user move the finger between stages. */
                    if (repeat < GX_REPEAT_SCORE)
                      {
                        gx_print_append_frame (self->print, &frame);
                        self->enroll_sets = g_renew (Gaokun3FeatureSet,
                                                     self->enroll_sets,
                                                     self->n_enroll + 1);
                        self->enroll_sets[self->n_enroll++] = feat;
                        accepted = TRUE;
                      }
                    else
                      {
                        gaokun3_feature_set_free (&feat);
                      }
                  }
              }
          }

        self->captured++;
        if (accepted)
          {
            gx_report_absent (dev);
            fpi_device_enroll_progress (dev, self->stage + 1, NULL, NULL);
            self->stage++;
            if (self->stage >= GX_ENROLL_STAGES)
              {
                gx_enroll_finish (self, NULL);
                break;
              }
            self->phase = GX_ENROLL_LIFT;
            self->deadline = g_get_monotonic_time () +
                             (gint64) GX_FINGER_TIMEOUT_MS * 1000;
            gx_schedule (self, 50);
            break;
          }

        if (!usable && self->captured < GX_FRAMES_PER_STAGE)
          {
            gx_schedule (self, 30);
            break;
          }

        /* Latched per touch: report once, then wait for the finger to lift
         * before accepting another attempt. */
        gx_report_absent (dev);
        {
          g_autoptr(GError) retry =
            fpi_device_retry_new_msg (FP_DEVICE_RETRY_GENERAL,
                                      usable ?
                                      "move your finger to a new spot" :
                                      "no usable frame; press again");

          fpi_device_enroll_progress (dev, self->stage, NULL,
                                      g_steal_pointer (&retry));
        }
        self->phase = GX_ENROLL_LIFT;
        self->deadline = g_get_monotonic_time () +
                         (gint64) GX_FINGER_TIMEOUT_MS * 1000;
        gx_schedule (self, 50);
      }
      break;

    case GX_ENROLL_LIFT:
      if (status == 0)
        {
          gx_refresh_base (self);
          self->phase = GX_ENROLL_WAIT;
          self->deadline = g_get_monotonic_time () +
                           (gint64) GX_FINGER_TIMEOUT_MS * 1000;
          gx_report_waiting (dev);
          gx_schedule (self, 50);
        }
      else if (g_get_monotonic_time () > self->deadline)
        {
          g_autoptr(GError) retry =
            fpi_device_retry_new_msg (FP_DEVICE_RETRY_REMOVE_FINGER,
                                      "finger did not lift");
          fpi_device_enroll_progress (dev, self->stage, NULL,
                                      g_steal_pointer (&retry));
          self->deadline = g_get_monotonic_time () +
                           (gint64) GX_FINGER_TIMEOUT_MS * 1000;
          gx_schedule (self, 50);
        }
      else
        {
          gx_schedule (self, 50);
        }
      break;

    case GX_VERIFY_WAIT:
      if (g_get_monotonic_time () > self->deadline)
        {
          gx_verify_finish (self, FPI_MATCH_FAIL, NULL);
          return;
        }
      if (status == 1)
        {
          gx_report_present (dev);
          self->deadline = g_get_monotonic_time () +
                           (gint64) GX_VERIFY_WINDOW_MS * 1000;
          self->phase = GX_VERIFY_CAPTURE;
          gx_schedule (self, 10);
        }
      else
        {
          gx_schedule (self, 50);
        }
      break;

    case GX_VERIFY_CAPTURE:
      {
        Gaokun3Frame frame;

        if (gx_capture_raw (self, self->raw) &&
            gx_decode (self->raw, self->base, &frame))
          match_frame (self, &frame);
        if (self->best_score >= GX_MATCH_SCORE)
          {
            gx_verify_finish (self, FPI_MATCH_SUCCESS, NULL);
            return;
          }
        if (status == 0 || g_get_monotonic_time () > self->deadline)
          {
            gx_verify_finish (self,
                              self->best_score >= GX_MATCH_SCORE ?
                              FPI_MATCH_SUCCESS : FPI_MATCH_FAIL,
                              NULL);
            return;
          }
        gx_schedule (self, 40);
      }
      break;

    default:
      break;
    }
}

/* ------------------------------------------------------------------ */
/* FpDevice vfuncs                                                    */

static void
dev_probe (FpDevice *dev)
{
  FpDeviceGaokun3Fpcmd *self = FPI_DEVICE_GAOKUN3_FPCMD (dev);

  if (!detect_sensor (self))
    {
      fpi_device_probe_complete (dev, NULL, NULL,
                                 fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                           "TLMM GPIO61/62: %s",
                                                           strerror (errno)));
      return;
    }
  if (self->focaltech)
    {
      fpi_device_set_nr_enroll_stages (dev, FT_ENROLL_STAGES);
      fpi_device_probe_complete (dev, "gaokun3_fte7001",
                                 "FocalTech FTE7001 (Gaokun3)", NULL);
    }
  else
    fpi_device_probe_complete (dev, "gaokun3_fpcmd",
                               "Goodix GDIX5125 (Gaokun3)", NULL);
}

static void
dev_open (FpDevice *dev)
{
  FpDeviceGaokun3Fpcmd *self = FPI_DEVICE_GAOKUN3_FPCMD (dev);
  const gchar *env = fpi_device_get_virtual_env (dev);
  const gchar *path = (env && *env) ? env : GX_DEFAULT_DEVICE;
  g_autoptr(GError) error = NULL;
  __u32 sensor;

  self->fd = open (path, O_RDWR | O_CLOEXEC);
  if (self->fd < 0)
    {
      fpi_device_open_complete (dev,
                                fpi_device_error_new_msg (FP_DEVICE_ERROR_GENERAL,
                                                          "open %s: %s", path,
                                                          strerror (errno)));
      return;
    }

  /* Only the bore ABI implements the read-direction GET_SENSOR ioctl.
   * It reverses the sensor IDs and returns plaintext FocalTech frames. */
  self->bore_abi = ioctl (self->fd, GAOKUN3_FPCMD_IOC_GET_SENSOR, &sensor) == 0;
  if (!self->bore_abi && errno != ENOTTY)
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                        "GET_SENSOR: %s", strerror (errno));
      goto fail;
    }
  sensor = self->focaltech ? GAOKUN3_FPCMD_SENSOR_FOCALTECH :
                            GAOKUN3_FPCMD_SENSOR_GOODIX;
  if (self->bore_abi)
    sensor ^= 1;

  /* Legacy Goodix-only kernels have no SET_SENSOR. */
  if (ioctl (self->fd, GAOKUN3_FPCMD_IOC_SET_SENSOR, &sensor) < 0 &&
      (errno != ENOTTY || self->focaltech || self->bore_abi))
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                        "SET_SENSOR: %s", strerror (errno));
      goto fail;
    }

  if (ioctl (self->fd, GAOKUN3_FPCMD_IOC_LOAD) < 0)
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                        "LOAD: %s", strerror (errno));
      goto fail;
    }

  if (self->focaltech)
    {
      for (int attempt = 0; ; attempt++)
        {
          if (ioctl (self->fd, GAOKUN3_FPCMD_IOC_INIT) == 0)
            break;
          if (attempt == 4 || (errno != EPROTO && errno != EBADMSG))
            {
              error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                                "INIT: %s", strerror (errno));
              goto fail;
            }
          g_usleep (40000);
        }
      self->needs_rearm = FALSE;
      fpi_device_open_complete (dev, NULL);
      return;
    }

  self->gpio_fd = gx_gpio_reset ();
  if (self->gpio_fd < 0)
    g_warning ("GPIO185 reset failed: %s; capture may fail", strerror (errno));

  if (ioctl (self->fd, GAOKUN3_FPCMD_IOC_INIT) < 0)
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                        "INIT: %s", strerror (errno));
      goto fail;
    }
  if (ioctl (self->fd, GAOKUN3_FPCMD_IOC_PROBE) < 0)
    {
      error = fpi_device_error_new_msg (FP_DEVICE_ERROR_PROTO,
                                        "PROBE: %s", strerror (errno));
      goto fail;
    }

  /* Best effort baseline; a finger may be on the sensor already. */
  gx_refresh_base (self);
  if (!self->base_ok)
    g_debug ("no clean baseline at open; will refresh later");
  fpi_device_open_complete (dev, NULL);
  return;

fail:
  /* Release the single-owner transport on every failed open, before releasing
   * the GPIO reset line, so a subsequent attempt can acquire the device. */
  ioctl (self->fd, GAOKUN3_FPCMD_IOC_UNLOAD);
  close (self->fd);
  self->fd = -1;
  gx_gpio_release (self->gpio_fd);
  self->gpio_fd = -1;
  self->base_ok = FALSE;
  fpi_device_open_complete (dev, g_steal_pointer (&error));
}

static void
dev_close (FpDevice *dev)
{
  FpDeviceGaokun3Fpcmd *self = FPI_DEVICE_GAOKUN3_FPCMD (dev);

  if (self->fd >= 0)
    {
      ioctl (self->fd, GAOKUN3_FPCMD_IOC_UNLOAD);
      close (self->fd);
      self->fd = -1;
    }
  gx_gpio_release (self->gpio_fd);
  self->gpio_fd = -1;
  self->base_ok = FALSE;
  fpi_device_close_complete (dev, NULL);
}

static void
dev_enroll (FpDevice *dev)
{
  FpDeviceGaokun3Fpcmd *self = FPI_DEVICE_GAOKUN3_FPCMD (dev);
  FpPrint *print = NULL;

  fpi_device_get_enroll_data (dev, &print);
  fpi_print_set_type (print, FPI_PRINT_RAW);
  self->print = g_object_ref (print);
  self->stage = 0;
  self->captured = 0;
  self->best_score = 0.0f;
  gx_free_enroll_sets (self);
  self->phase = GX_ENROLL_WAIT;
  self->deadline = g_get_monotonic_time () +
                   (gint64) GX_FINGER_TIMEOUT_MS * 1000;

  self->retries = 0;
  if (!self->focaltech && !self->base_ok)
    gx_refresh_base (self);
  gx_report_waiting (dev);
  gx_schedule (self, 50);
}

static void
dev_verify (FpDevice *dev)
{
  FpDeviceGaokun3Fpcmd *self = FPI_DEVICE_GAOKUN3_FPCMD (dev);
  FpPrint *print = NULL;

  fpi_device_get_verify_data (dev, &print);
  self->templates = NULL;
  self->n_templates = gx_print_load_templates (print, self->focaltech, &self->templates);
  self->best_score = 0.0f;
  self->phase = GX_VERIFY_WAIT;
  self->deadline = g_get_monotonic_time () +
                   (gint64) GX_FINGER_TIMEOUT_MS * 1000;

  if (self->n_templates == 0)
    {
      gx_verify_finish (self, FPI_MATCH_ERROR,
                        fpi_device_error_new_msg (FP_DEVICE_ERROR_DATA_INVALID,
                                                  "print has no usable frames"));
      return;
    }
  self->retries = 0;
  if (!self->focaltech && !self->base_ok)
    gx_refresh_base (self);
  gx_report_waiting (dev);
  gx_schedule (self, 50);
}

static void
dev_cancel (FpDevice *dev)
{
  /* The running tick checks fpi_device_action_is_cancelled() and completes. */
}

static void
fpi_device_gaokun3_fpcmd_init (FpDeviceGaokun3Fpcmd *self)
{
  self->fd = -1;
  self->gpio_fd = -1;
  self->phase = GX_IDLE;
  self->base = g_new0 (uint16_t, GX_PIXELS);
  self->raw = g_new0 (uint16_t, GX_PIXELS);
}

static void
fpi_device_gaokun3_fpcmd_finalize (GObject *object)
{
  FpDeviceGaokun3Fpcmd *self = FPI_DEVICE_GAOKUN3_FPCMD (object);

  g_clear_pointer (&self->base, g_free);
  g_clear_pointer (&self->raw, g_free);
  g_clear_pointer (&self->templates, g_free);
  gx_free_enroll_sets (self);
  g_clear_object (&self->print);
  if (self->fd >= 0)
    close (self->fd);
  if (self->gpio_fd >= 0)
    gx_gpio_release (self->gpio_fd);

  G_OBJECT_CLASS (fpi_device_gaokun3_fpcmd_parent_class)->finalize (object);
}

static const FpIdEntry driver_ids[] = {
  { .virtual_envvar = "FP_GAOKUN3_FPCMD" },
  { .virtual_envvar = NULL },
};

static void
fpi_device_gaokun3_fpcmd_class_init (FpDeviceGaokun3FpcmdClass *klass)
{
  FpDeviceClass *dev_class = FP_DEVICE_CLASS (klass);
  GObjectClass *object_class = G_OBJECT_CLASS (klass);

  object_class->finalize = fpi_device_gaokun3_fpcmd_finalize;

  dev_class->id = "gaokun3_fpcmd";
  dev_class->full_name = "Goodix GDIX5125 (Gaokun3)";
  dev_class->type = FP_DEVICE_TYPE_VIRTUAL;
  dev_class->id_table = driver_ids;
  dev_class->scan_type = FP_SCAN_TYPE_PRESS;
  dev_class->nr_enroll_stages = GX_ENROLL_STAGES;
  dev_class->temp_hot_seconds = -1;

  dev_class->probe = dev_probe;
  dev_class->open = dev_open;
  dev_class->close = dev_close;
  dev_class->enroll = dev_enroll;
  dev_class->verify = dev_verify;
  dev_class->cancel = dev_cancel;

  fpi_device_class_auto_initialize_features (dev_class);
}
