/**
 * @file foc_text.h
 * @brief Printf-style text formatting that stays in single precision.
 *
 * foc_printf() and foc_snprintf() take a format string and arguments, like
 * printf. Floats are packed by a typed overload, not by C varargs, so the
 * compiler does not promote them to double or call the soft-float helpers.
 * A later .c file can call the same names; the C macros pack arguments with
 * _Generic.
 */
#ifndef FOC_TEXT_H
#define FOC_TEXT_H

#include "foc_compat.h"

#include <stddef.h>
#include <stdint.h>

FOC_BEGIN_EXTERN_C

/**
 * @brief Kind of one packed foc_printf argument.
 */
typedef enum FocTextKind {
  FOC_TEXT_U32 = 0, /**< Unsigned or signed integer stored in bits. */
  FOC_TEXT_F32 = 1, /**< IEEE-754 single-precision bits. */
  FOC_TEXT_STR = 2  /**< Pointer to a NUL-terminated string, stored in bits. */
} FocTextKind;

/**
 * @brief One argument already converted to a 32-bit payload.
 *
 * Floats are bit-copied, not cast, so 1.5f does not become a double.
 */
typedef struct FocTextArg {
  uint8_t kind;  /**< FocTextKind value. */
  uint32_t bits; /**< Integer, float bits, or string pointer. */
} FocTextArg;

/**
 * @brief Format into a buffer. Does not call printf and does not use double.
 * @param out Destination buffer. Null returns 0.
 * @param capacity Buffer size including the final NUL. 0 returns 0.
 * @param fmt printf-style format. Supports %% %u %d %s %c and %f with width
 *            and precision, for example %6.2f. The l and h modifiers are ignored.
 * @param args Packed arguments. Null is allowed when arg_count is 0.
 * @param arg_count Number of packed arguments.
 * @return Number of characters stored, not counting the NUL. Truncated output
 *         is still NUL-terminated when capacity is at least 1.
 */
size_t foc_text_snprintf(char *out, size_t capacity, const char *fmt, const FocTextArg *args,
                         size_t arg_count);

/**
 * @brief Format a line and queue it on USB CDC.
 * @param fmt Format string. See foc_text_snprintf().
 * @param args Packed arguments.
 * @param arg_count Number of packed arguments.
 */
void foc_text_printf(const char *fmt, const FocTextArg *args, size_t arg_count);

/**
 * @brief Pack an unsigned integer argument.
 * @param value Integer bits.
 * @return Packed argument of kind FOC_TEXT_U32.
 */
FocTextArg foc_text_pack_u(uint32_t value);

/**
 * @brief Pack a single-precision argument without promoting it.
 * @param value Float to bit-copy.
 * @return Packed argument of kind FOC_TEXT_F32.
 */
FocTextArg foc_text_pack_f(float value);

/**
 * @brief Pack a string argument.
 * @param value String pointer. Null is stored as a null pointer.
 * @return Packed argument of kind FOC_TEXT_STR.
 */
FocTextArg foc_text_pack_s(const char *value);

FOC_END_EXTERN_C

#ifdef __cplusplus

#include <type_traits>

/**
 * @brief Pack a float for foc_printf. Not a varargs call, so it stays float.
 * @param value Float argument.
 * @return Packed argument.
 */
inline FocTextArg foc_text_pack(float value) { return foc_text_pack_f(value); }

/**
 * @brief Pack a string for foc_printf.
 * @param value String argument. Null is allowed.
 * @return Packed argument.
 */
inline FocTextArg foc_text_pack(const char *value) { return foc_text_pack_s(value); }

/**
 * @brief Pack a mutable string for foc_printf.
 * @param value String argument.
 * @return Packed argument.
 */
inline FocTextArg foc_text_pack(char *value) { return foc_text_pack_s(value); }

/**
 * @brief Reject double so a missing f suffix cannot pull in soft-float.
 * @param value Unused.
 * @return Never returns.
 */
FocTextArg foc_text_pack(double value) = delete;

/**
 * @brief Pack an integer or enum as a 32-bit payload.
 * @param value Integer or enum argument.
 * @return Packed argument.
 */
template <typename T>
inline typename std::enable_if<std::is_integral<T>::value || std::is_enum<T>::value, FocTextArg>::type
foc_text_pack(T value) {
  return foc_text_pack_u(static_cast<uint32_t>(value));
}

/**
 * @brief Format into a buffer. Call this like snprintf, without a cursor variable.
 * @param out Destination buffer.
 * @param capacity Buffer size including the final NUL.
 * @param fmt Format string.
 * @param args Values matching the format conversions.
 * @return Characters stored, not counting the NUL.
 */
template <typename... Args>
inline size_t foc_snprintf(char *out, size_t capacity, const char *fmt, Args... args) {
  if constexpr (sizeof...(Args) == 0) {
    return foc_text_snprintf(out, capacity, fmt, NULL, 0U);
  } else {
    const FocTextArg packed[] = {foc_text_pack(args)...};
    return foc_text_snprintf(out, capacity, fmt, packed, sizeof...(Args));
  }
}

/**
 * @brief Write one formatted line to USB CDC. Call this like printf.
 * @param fmt Format string.
 * @param args Values matching the format conversions.
 */
template <typename... Args>
inline void foc_printf(const char *fmt, Args... args) {
  if constexpr (sizeof...(Args) == 0) {
    foc_text_printf(fmt, NULL, 0U);
  } else {
    const FocTextArg packed[] = {foc_text_pack(args)...};
    foc_text_printf(fmt, packed, sizeof...(Args));
  }
}

#else

/**
 * @brief Pack one C argument as an integer, float, or string.
 * @param x Argument expression.
 * @return FocTextArg selected by the type of x.
 */
#define FOC_PACK(x)                                                                 \
  _Generic((0, (x)), float: foc_text_pack_f, char *: foc_text_pack_s,              \
           const char *: foc_text_pack_s, default: foc_text_pack_u)(x)

#define FOC_NARGS(...)                                                                                               \
  FOC_NARGS_I(dummy, ##__VA_ARGS__, 40, 39, 38, 37, 36, 35, 34, 33, 32, 31, 30, 29, 28, 27, 26, 25, 24, 23, 22, 21, \
              20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 9, 8, 7, 6, 5, 4, 3, 2, 1, 0)
#define FOC_NARGS_I(_dummy, _1, _2, _3, _4, _5, _6, _7, _8, _9, _10, _11, _12, _13, _14, _15, _16, _17, _18, _19,    \
                    _20, _21, _22, _23, _24, _25, _26, _27, _28, _29, _30, _31, _32, _33, _34, _35, _36, _37, _38,    \
                    _39, _40, N, ...)                                                                                \
  N
#define FOC_PACK_DISPATCH(n, ...) FOC_PACK_DISPATCH2(n, __VA_ARGS__)
#define FOC_PACK_DISPATCH2(n, ...) FOC_PACK_##n(__VA_ARGS__)
#define FOC_PACKS(...) FOC_PACK_DISPATCH(FOC_NARGS(__VA_ARGS__), ##__VA_ARGS__)
#define FOC_PACK_0(...) foc_text_pack_u(0)
#define FOC_PACK_1(a) FOC_PACK(a)
#define FOC_PACK_2(a, ...) FOC_PACK(a), FOC_PACK_1(__VA_ARGS__)
#define FOC_PACK_3(a, ...) FOC_PACK(a), FOC_PACK_2(__VA_ARGS__)
#define FOC_PACK_4(a, ...) FOC_PACK(a), FOC_PACK_3(__VA_ARGS__)
#define FOC_PACK_5(a, ...) FOC_PACK(a), FOC_PACK_4(__VA_ARGS__)
#define FOC_PACK_6(a, ...) FOC_PACK(a), FOC_PACK_5(__VA_ARGS__)
#define FOC_PACK_7(a, ...) FOC_PACK(a), FOC_PACK_6(__VA_ARGS__)
#define FOC_PACK_8(a, ...) FOC_PACK(a), FOC_PACK_7(__VA_ARGS__)
#define FOC_PACK_9(a, ...) FOC_PACK(a), FOC_PACK_8(__VA_ARGS__)
#define FOC_PACK_10(a, ...) FOC_PACK(a), FOC_PACK_9(__VA_ARGS__)
#define FOC_PACK_11(a, ...) FOC_PACK(a), FOC_PACK_10(__VA_ARGS__)
#define FOC_PACK_12(a, ...) FOC_PACK(a), FOC_PACK_11(__VA_ARGS__)
#define FOC_PACK_13(a, ...) FOC_PACK(a), FOC_PACK_12(__VA_ARGS__)
#define FOC_PACK_14(a, ...) FOC_PACK(a), FOC_PACK_13(__VA_ARGS__)
#define FOC_PACK_15(a, ...) FOC_PACK(a), FOC_PACK_14(__VA_ARGS__)
#define FOC_PACK_16(a, ...) FOC_PACK(a), FOC_PACK_15(__VA_ARGS__)
#define FOC_PACK_17(a, ...) FOC_PACK(a), FOC_PACK_16(__VA_ARGS__)
#define FOC_PACK_18(a, ...) FOC_PACK(a), FOC_PACK_17(__VA_ARGS__)
#define FOC_PACK_19(a, ...) FOC_PACK(a), FOC_PACK_18(__VA_ARGS__)
#define FOC_PACK_20(a, ...) FOC_PACK(a), FOC_PACK_19(__VA_ARGS__)
#define FOC_PACK_21(a, ...) FOC_PACK(a), FOC_PACK_20(__VA_ARGS__)
#define FOC_PACK_22(a, ...) FOC_PACK(a), FOC_PACK_21(__VA_ARGS__)
#define FOC_PACK_23(a, ...) FOC_PACK(a), FOC_PACK_22(__VA_ARGS__)
#define FOC_PACK_24(a, ...) FOC_PACK(a), FOC_PACK_23(__VA_ARGS__)
#define FOC_PACK_25(a, ...) FOC_PACK(a), FOC_PACK_24(__VA_ARGS__)
#define FOC_PACK_26(a, ...) FOC_PACK(a), FOC_PACK_25(__VA_ARGS__)
#define FOC_PACK_27(a, ...) FOC_PACK(a), FOC_PACK_26(__VA_ARGS__)
#define FOC_PACK_28(a, ...) FOC_PACK(a), FOC_PACK_27(__VA_ARGS__)
#define FOC_PACK_29(a, ...) FOC_PACK(a), FOC_PACK_28(__VA_ARGS__)
#define FOC_PACK_30(a, ...) FOC_PACK(a), FOC_PACK_29(__VA_ARGS__)
#define FOC_PACK_31(a, ...) FOC_PACK(a), FOC_PACK_30(__VA_ARGS__)
#define FOC_PACK_32(a, ...) FOC_PACK(a), FOC_PACK_31(__VA_ARGS__)
#define FOC_PACK_33(a, ...) FOC_PACK(a), FOC_PACK_32(__VA_ARGS__)
#define FOC_PACK_34(a, ...) FOC_PACK(a), FOC_PACK_33(__VA_ARGS__)
#define FOC_PACK_35(a, ...) FOC_PACK(a), FOC_PACK_34(__VA_ARGS__)
#define FOC_PACK_36(a, ...) FOC_PACK(a), FOC_PACK_35(__VA_ARGS__)
#define FOC_PACK_37(a, ...) FOC_PACK(a), FOC_PACK_36(__VA_ARGS__)
#define FOC_PACK_38(a, ...) FOC_PACK(a), FOC_PACK_37(__VA_ARGS__)
#define FOC_PACK_39(a, ...) FOC_PACK(a), FOC_PACK_38(__VA_ARGS__)
#define FOC_PACK_40(a, ...) FOC_PACK(a), FOC_PACK_39(__VA_ARGS__)

/**
 * @brief Format into a buffer. Same call shape as snprintf.
 * @param out Destination buffer.
 * @param cap Buffer size including the final NUL.
 * @param fmt Format string.
 */
#define foc_snprintf(out, cap, fmt, ...) \
  foc_text_snprintf((out), (cap), (fmt), (const FocTextArg[]){FOC_PACKS(__VA_ARGS__)}, (size_t)FOC_NARGS(__VA_ARGS__))

/**
 * @brief Write one formatted line to USB CDC. Same call shape as printf.
 * @param fmt Format string.
 */
#define foc_printf(fmt, ...) \
  foc_text_printf((fmt), (const FocTextArg[]){FOC_PACKS(__VA_ARGS__)}, (size_t)FOC_NARGS(__VA_ARGS__))

#endif

#endif /* FOC_TEXT_H */
