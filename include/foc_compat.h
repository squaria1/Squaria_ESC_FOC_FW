/**
 * @file foc_compat.h
 * @brief C and C++ linkage helpers.
 *
 * Public headers in this firmware are valid C. C++ translation units wrap the
 * same declarations in extern "C". A later pure-C port keeps these headers and
 * renames the C-subset sources from .cpp to .c.
 */
#ifndef FOC_COMPAT_H
#define FOC_COMPAT_H

#ifdef __cplusplus
#define FOC_BEGIN_EXTERN_C extern "C" {
#define FOC_END_EXTERN_C }
#else
#define FOC_BEGIN_EXTERN_C
#define FOC_END_EXTERN_C
#endif

#if defined(__cplusplus)
#define FOC_STATIC_ASSERT(cond, msg) static_assert((cond), msg)
#else
#define FOC_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#endif

#endif
