/* SPDX-License-Identifier: LGPL-2.1-or-later
 * FTE7001 frame format and calibration based on grayawa/gaokun3-focalfp-fprintd.
 */
#include "focaltech.h"
#include "gaokun3_fpcmd.h"

#include <errno.h>
#include <math.h>
#include <openssl/evp.h>
#include <sys/ioctl.h>

#define FT_PIXELS (FT_WIDTH * FT_HEIGHT)
#define FT_BYTES (FT_PIXELS * sizeof (uint16_t))

/* linux/dev returns the MCU's fixed-format encrypted SRAM payload. */
static gboolean
decrypt_frame (guint8 *bytes)
{
  static const guint8 key[] = {
    0xeb, 0x4a, 0xa0, 0x13, 0x68, 0xd8, 0x46, 0x47,
    0x0d, 0x2b, 0xae, 0xe3, 0x9d, 0x02, 0x0f, 0xdf
  };
  static const guint8 iv[] = {
    0xd5, 0xaa, 0x36, 0xa5, 0x4b, 0x7b, 0x18, 0x35,
    0xf2, 0x37, 0xd3, 0xf0, 0xc5, 0x45, 0x49, 0xbb
  };
  EVP_CIPHER_CTX *ctx = EVP_CIPHER_CTX_new ();
  int len, tail;
  gboolean ok;

  if (!ctx)
    return FALSE;
  ok = EVP_DecryptInit_ex (ctx, EVP_aes_128_cbc (), NULL, key, iv) == 1 &&
       EVP_CIPHER_CTX_set_padding (ctx, 0) == 1 &&
       EVP_DecryptUpdate (ctx, bytes, &len, bytes, FT_BYTES) == 1 &&
       EVP_DecryptFinal_ex (ctx, bytes + len, &tail) == 1 &&
       len + tail == FT_BYTES;
  EVP_CIPHER_CTX_free (ctx);
  return ok;
}

static float
local_mean (const float *src, int x, int y, int radius)
{
  int left = MAX (0, x - radius);
  int right = MIN (FT_WIDTH - 1, x + radius);
  int top = MAX (0, y - radius);
  int bottom = MIN (FT_HEIGHT - 1, y + radius);
  float sum = 0;

  for (int row = top; row <= bottom; row++)
    for (int col = left; col <= right; col++)
      sum += src[row * FT_WIDTH + col];
  return sum / ((right - left + 1) * (bottom - top + 1));
}

/* Remove the slow pressure gradient and smooth pixel noise. Reject
 * low-energy frames before normalizing contrast for the shared matcher. */
static gboolean
decode_frame (const uint16_t *raw, Gaokun3Frame *frame)
{
  g_autofree float *samples = g_new (float, FT_PIXELS);
  g_autofree float *detail = g_new (float, FT_PIXELS);
  double energy = 0;

  for (int i = 0; i < FT_PIXELS; i++)
    samples[i] = GUINT16_FROM_LE (raw[i]);
  samples[0] = samples[1]; /* MCU spike at the first sample. */
  for (int i = 0; i < FT_PIXELS; i++)
    detail[i] = samples[i] - local_mean (samples, i % FT_WIDTH, i / FT_WIDTH, 5);
  for (int i = 0; i < FT_PIXELS; i++)
    {
      samples[i] = local_mean (detail, i % FT_WIDTH, i / FT_WIDTH, 1);
      energy += samples[i] * samples[i];
    }

  double rms = sqrt (energy / FT_PIXELS);
  if (rms < 10.0)
    return FALSE;

  frame->width = FT_WIDTH;
  frame->height = FT_HEIGHT;
  for (int i = 0; i < FT_PIXELS; i++)
    frame->pixels[i] = CLAMP (128 + samples[i] * 50 / rms, 0, 255);
  return gaokun3_quality_check (frame, NULL, NULL);
}

gboolean
ft_capture (int fd, gboolean plaintext, Gaokun3Frame *frame)
{
  g_autofree uint16_t *raw = g_malloc0 (FT_BYTES + EVP_MAX_BLOCK_LENGTH);
  struct gaokun3_fpcmd_capture cap = {
    .image_bytes = FT_BYTES,
    .user_ptr = (guintptr) raw,
  };
  gboolean ok = FALSE;

  if (ioctl (fd, GAOKUN3_FPCMD_IOC_CAPTURE, &cap) == 0)
    {
      if (cap.image_bytes != FT_BYTES ||
          (!plaintext && !decrypt_frame ((guint8 *) raw)))
        errno = EPROTO;
      else if (!(ok = decode_frame (raw, frame)))
        errno = ENODATA;
    }
  OPENSSL_cleanse (raw, FT_BYTES);
  return ok;
}
