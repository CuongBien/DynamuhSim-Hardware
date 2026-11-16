#pragma once
#include <cstddef>
#include <cstdint>

namespace Communication {
// Transport validation is independent of a motion command's much shorter TTL.
inline const char *httpResponseError(int status, int length, size_t received,
                                     uint32_t elapsed, uint32_t limit) {
  if (status != 200) return "not_parsed:http_error";
  if (length <= 0 || length > 1024) return "not_parsed:invalid_content_length";
  if (received != size_t(length)) return "not_parsed:partial_body";
  if (elapsed >= limit) return "not_parsed:response_deadline";
  return nullptr;
}
}
