#ifndef WBR_MATH_H
#define WBR_MATH_H

#if defined(__GNUC__) || defined(__clang__)
#define WBR_ISFINITE(value) (__builtin_isfinite(value) != 0)
#define WBR_ISNAN(value) (__builtin_isnan(value) != 0)
#define WBR_SIGNBIT(value) (__builtin_signbit(value) != 0)
#else
#include <math.h>
#define WBR_ISFINITE(value) (isfinite(value) != 0)
#define WBR_ISNAN(value) (isnan(value) != 0)
#define WBR_SIGNBIT(value) (signbit(value) != 0)
#endif

#ifdef isfinite
#undef isfinite
#endif
#define isfinite(value) WBR_ISFINITE(value)

#ifdef isnan
#undef isnan
#endif
#define isnan(value) WBR_ISNAN(value)

#ifdef signbit
#undef signbit
#endif
#define signbit(value) WBR_SIGNBIT(value)

#endif
