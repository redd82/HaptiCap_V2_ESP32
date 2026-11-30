#ifndef UTCTIME_H
#define UTCTIME_H

#include <stdint.h>

namespace UtcTime {
inline bool epoch(int year, int month, int day, int hour, int minute, int second,
                  int64_t &result) {
  if (year < 1970 || year > 2099 || month < 1 || month > 12 ||
      hour < 0 || hour > 23 || minute < 0 || minute > 59 ||
      second < 0 || second > 59) return false;
  const int monthDays[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
  const bool leap = year % 4 == 0 && (year % 100 != 0 || year % 400 == 0);
  const int maxDay = monthDays[month - 1] + (month == 2 && leap ? 1 : 0);
  if (day < 1 || day > maxDay) return false;
  int64_t days = 0;
  for (int y = 1970; y < year; ++y)
    days += 365 + (y % 4 == 0 && (y % 100 != 0 || y % 400 == 0) ? 1 : 0);
  for (int m = 1; m < month; ++m)
    days += monthDays[m - 1] + (m == 2 && leap ? 1 : 0);
  result = ((days + day - 1) * 24 + hour) * 3600 + minute * 60 + second;
  return true;
}
}

#endif
