#pragma once
#include <cstddef>
#include <cstring>
#include <string>
#define SERIAL_8N1 0
inline std::string uartCommands;
inline int uartBegins = 0, uartEnds = 0;
inline bool uartFail = false;
inline std::string uartReply = "SET MODE 1\r\n";
inline size_t uartReplyPos = 0;
inline int uartMissedReplies = 0;
inline bool uartReplyActive = false;
class HardwareSerial {
 public:
  explicit HardwareSerial(int n) { if (n != (FREEINK_DEVICE_METALIO_EINK4_PLUS ? 1 : 2)) __builtin_abort(); }
  void begin(int baud, int, int rx, int tx) {
    if (baud != 115200 || rx != (FREEINK_DEVICE_METALIO_EINK4_PLUS ? 38 : 47) ||
        tx != (FREEINK_DEVICE_METALIO_EINK4_PLUS ? 39 : 48)) __builtin_abort();
    ++uartBegins;
    uartReplyActive = false;
  }
  size_t print(const char* text) {
    uartCommands += text;
    if (strstr(text, "AT+MODE=1")) {
      uartReplyPos = 0;
      uartReplyActive = uartMissedReplies == 0;
      if (uartMissedReplies > 0) --uartMissedReplies;
    }
    return uartFail ? 0 : strlen(text);
  }
  int available() { return uartReplyActive ? static_cast<int>(uartReply.size() - uartReplyPos) : 0; }
  int read() { return available() ? uartReply[uartReplyPos++] : -1; }
  void flush() {}
  void end() { ++uartEnds; uartReplyActive = false; }
};
