/**
 * @file motion_command.h
 * @brief USB CDC text commands.
 *
 * Commands are single lines: spin, m, rate, cap, capdiv, rx, recover, torque,
 * cal, and stop. Parsing uses pointer and out-parameter style so the same
 * functions can move to a .c file.
 */
#ifndef MOTION_COMMAND_H
#define MOTION_COMMAND_H

#include <stdbool.h>

#include "foc_compat.h"

FOC_BEGIN_EXTERN_C

/**
 * @brief Parse a signed decimal float and advance the cursor.
 * @param text In/out cursor. Leading spaces are skipped. Not NULL.
 * @param value Parsed magnitude with sign. Unchanged on failure.
 * @return true when at least one digit was consumed.
 */
bool motion_parse_float(const char **text, float *value);

/**
 * @brief Arm the current target_rad_s values and print them.
 */
void motion_command_apply_targets(void);

/**
 * @brief Execute one already-terminated command line.
 * @param line Mutable NUL-terminated line. Case is folded to lower case.
 */
void motion_command_handle(char *line);

/**
 * @brief Drain USB CDC bytes into command lines.
 *
 * A CR or LF executes the buffered line. The buffer is not echo'd.
 */
void motion_command_poll(void);

FOC_END_EXTERN_C

#endif
