#ifndef U64_FORMAT_H
#define U64_FORMAT_H

#include <stddef.h>
#include <stdint.h>

#define U64_FORMAT_BUFFER_SIZE 21U

static inline void U64FormatDecimal(uint64_t value,
                                    char *buffer,
                                    size_t buffer_size)
{
  char reversed[20];
  size_t digits = 0U;
  size_t output = 0U;

  if ((buffer == NULL) || (buffer_size == 0U))
  {
    return;
  }

  do
  {
    reversed[digits++] = (char)('0' + (value % 10ULL));
    value /= 10ULL;
  } while ((value != 0ULL) && (digits < sizeof(reversed)));

  if (digits >= buffer_size)
  {
    buffer[0] = '\0';
    return;
  }

  while (digits > 0U)
  {
    buffer[output++] = reversed[--digits];
  }
  buffer[output] = '\0';
}

#endif /* U64_FORMAT_H */
