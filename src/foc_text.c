/**
 * @file foc_text.c
 * @brief One shared printf-style formatter. Call sites do not inline it.
 */
#include "foc_text.h"

#include <stdbool.h>
#include <string.h>

#include "board_debug.h"

/** @brief USB line buffer used by foc_text_printf(). The longest boot line fits. */
#define kFocTextLineCapacity (768U)

/**
 * @brief Append one character when the buffer has room for it and a NUL.
 * @param out Destination buffer.
 * @param capacity Buffer size including the final NUL.
 * @param used Characters already stored.
 * @param value Character to append.
 * @return Updated used count. out is NUL-terminated when capacity is at least 1.
 */
static size_t foc_text_putc(char *out, size_t capacity, size_t used, char value) {
  if (used + 1U < capacity) {
    out[used] = value;
    ++used;
  }
  if (capacity > 0U) {
    out[used < capacity ? used : capacity - 1U] = '\0';
  }
  return used;
}

/**
 * @brief Append a string.
 * @param out Destination buffer.
 * @param capacity Buffer size including the final NUL.
 * @param used Characters already stored.
 * @param text String to append. Null appends nothing.
 * @return Updated used count.
 */
static size_t foc_text_puts(char *out, size_t capacity, size_t used, const char *text) {
  if (text == NULL) {
    return used;
  }
  while (*text != '\0') {
    used = foc_text_putc(out, capacity, used, *text);
    ++text;
  }
  return used;
}

/**
 * @brief Write unsigned decimal digits into a small buffer.
 * @param dst Destination, at least 11 bytes.
 * @param value Integer to format.
 * @return Number of digits stored, not counting the NUL.
 */
static size_t foc_text_digits(char *dst, uint32_t value) {
  char reversed[10];
  uint8_t count = 0U;
  do {
    reversed[count] = (char)('0' + (value % 10U));
    value /= 10U;
    ++count;
  } while (value != 0U && count < (uint8_t)sizeof(reversed));
  size_t length = 0U;
  while (count > 0U) {
    --count;
    dst[length] = reversed[count];
    ++length;
  }
  dst[length] = '\0';
  return length;
}

/**
 * @brief Append text, padding on the left to width.
 * @param out Destination buffer.
 * @param capacity Buffer size including the final NUL.
 * @param used Characters already stored.
 * @param text Field contents.
 * @param width Minimum field width. 0 means no padding.
 * @return Updated used count.
 */
static size_t foc_text_field(char *out, size_t capacity, size_t used, const char *text, unsigned width) {
  size_t length = 0U;
  if (text != NULL) {
    while (text[length] != '\0') {
      ++length;
    }
  }
  while (width > length) {
    used = foc_text_putc(out, capacity, used, ' ');
    --width;
  }
  return foc_text_puts(out, capacity, used, text);
}

/**
 * @brief Append a signed single-precision value with a fixed number of decimals.
 * @param out Destination buffer.
 * @param capacity Buffer size including the final NUL.
 * @param used Characters already stored.
 * @param value Value to format.
 * @param width Minimum field width, including the sign and decimal point.
 * @param decimals Digits after the decimal point, clamped to 6. 0 omits the point.
 * @return Updated used count.
 */
static size_t foc_text_f32(char *out, size_t capacity, size_t used, float value, unsigned width,
                           unsigned decimals) {
  if (value != value) {
    return foc_text_field(out, capacity, used, "nan", width);
  }
  if (decimals > 6U) {
    decimals = 6U;
  }
  const int negative = value < 0.0f;
  float magnitude = negative ? -value : value;
  if (magnitude > 1.0e9f) {
    return foc_text_field(out, capacity, used, negative ? "-inf" : "inf", width);
  }
  uint32_t scale = 1U;
  for (unsigned i = 0U; i < decimals; ++i) {
    scale *= 10U;
  }
  uint32_t whole = (uint32_t)magnitude;
  uint32_t fraction = 0U;
  if (decimals > 0U) {
    fraction = (uint32_t)((magnitude - (float)whole) * (float)scale + 0.5f);
    if (fraction >= scale) {
      fraction -= scale;
      ++whole;
    }
  } else {
    whole = (uint32_t)(magnitude + 0.5f);
  }
  char body[24];
  size_t body_used = 0U;
  if (negative) {
    body[body_used++] = '-';
  }
  body_used += foc_text_digits(body + body_used, whole);
  if (decimals > 0U) {
    body[body_used++] = '.';
    uint32_t place = scale / 10U;
    for (unsigned i = 0U; i < decimals; ++i) {
      body[body_used++] = (char)('0' + (place == 0U ? 0U : (fraction / place) % 10U));
      place /= 10U;
    }
  }
  body[body_used] = '\0';
  return foc_text_field(out, capacity, used, body, width);
}

FocTextArg foc_text_pack_u(uint32_t value) {
  FocTextArg arg;
  arg.kind = (uint8_t)FOC_TEXT_U32;
  arg.bits = value;
  return arg;
}

FocTextArg foc_text_pack_f(float value) {
  FocTextArg arg;
  arg.kind = (uint8_t)FOC_TEXT_F32;
  memcpy(&arg.bits, &value, sizeof(arg.bits));
  return arg;
}

FocTextArg foc_text_pack_s(const char *value) {
  FocTextArg arg;
  arg.kind = (uint8_t)FOC_TEXT_STR;
  arg.bits = (uint32_t)(uintptr_t)value;
  return arg;
}

/**
 * @brief Read the next packed argument, or zero when the list is short.
 * @param args Argument list. Null is treated as empty.
 * @param arg_count Number of arguments in the list.
 * @param index Index to read. Advanced by one when it was in range.
 * @return The argument, or a zero integer when index is past the end.
 */
static FocTextArg foc_text_take(const FocTextArg *args, size_t arg_count, size_t *index) {
  if (args != NULL && index != NULL && *index < arg_count) {
    return args[(*index)++];
  }
  return foc_text_pack_u(0U);
}

size_t foc_text_snprintf(char *out, size_t capacity, const char *fmt, const FocTextArg *args, size_t arg_count) {
  size_t used = 0U;
  size_t index = 0U;
  if (out == NULL || capacity == 0U) {
    return 0U;
  }
  out[0] = '\0';
  if (fmt == NULL) {
    return 0U;
  }
  while (*fmt != '\0') {
    if (*fmt != '%') {
      used = foc_text_putc(out, capacity, used, *fmt);
      ++fmt;
      continue;
    }
    ++fmt;
    if (*fmt == '%') {
      used = foc_text_putc(out, capacity, used, '%');
      ++fmt;
      continue;
    }
    while (*fmt == '0' || *fmt == '-' || *fmt == '+' || *fmt == ' ' || *fmt == '#') {
      ++fmt;
    }
    unsigned width = 0U;
    while (*fmt >= '0' && *fmt <= '9') {
      width = width * 10U + (unsigned)(*fmt - '0');
      ++fmt;
    }
    unsigned decimals = 6U;
    int have_decimals = 0;
    if (*fmt == '.') {
      have_decimals = 1;
      decimals = 0U;
      ++fmt;
      while (*fmt >= '0' && *fmt <= '9') {
        decimals = decimals * 10U + (unsigned)(*fmt - '0');
        ++fmt;
      }
    }
    while (*fmt == 'l' || *fmt == 'h' || *fmt == 'z' || *fmt == 't') {
      ++fmt;
    }
    const char spec = *fmt;
    if (spec == '\0') {
      break;
    }
    ++fmt;
    const FocTextArg arg = foc_text_take(args, arg_count, &index);
    if (spec == 's') {
      const char *text = arg.kind == (uint8_t)FOC_TEXT_STR ? (const char *)(uintptr_t)arg.bits : "";
      used = foc_text_field(out, capacity, used, text, width);
    } else if (spec == 'c') {
      used = foc_text_putc(out, capacity, used, (char)arg.bits);
    } else if (spec == 'd' || spec == 'i') {
      char body[16];
      uint32_t magnitude = arg.bits;
      size_t body_used = 0U;
      if ((int32_t)arg.bits < 0) {
        body[body_used++] = '-';
        magnitude = 0U - arg.bits;
      }
      body_used += foc_text_digits(body + body_used, magnitude);
      body[body_used] = '\0';
      used = foc_text_field(out, capacity, used, body, width);
    } else if (spec == 'u') {
      char body[16];
      foc_text_digits(body, arg.bits);
      used = foc_text_field(out, capacity, used, body, width);
    } else if (spec == 'f' || spec == 'F') {
      float value = 0.0f;
      if (arg.kind == (uint8_t)FOC_TEXT_F32) {
        memcpy(&value, &arg.bits, sizeof(value));
      }
      used = foc_text_f32(out, capacity, used, value, width, have_decimals ? decimals : 6U);
    }
  }
  return used;
}

void foc_text_printf(const char *fmt, const FocTextArg *args, size_t arg_count) {
  char line[kFocTextLineCapacity];
  const size_t length = foc_text_snprintf(line, sizeof(line), fmt, args, arg_count);
  if (length > 0U) {
    (void)board_debug_write((const uint8_t *)line, (uint32_t)length);
  }
}
