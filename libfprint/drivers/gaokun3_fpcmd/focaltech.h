/* SPDX-License-Identifier: LGPL-2.1-or-later */
#pragma once

#include <glib.h>
#include "gaokun3-matcher.h"

#define FT_WIDTH 40
#define FT_HEIGHT 196
#define FT_ENROLL_STAGES 10

gboolean ft_capture (int fd, gboolean plaintext, Gaokun3Frame *frame);
