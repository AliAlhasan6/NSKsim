#pragma once
#include <cstdint>
#include <string_view>

namespace k4 {
enum class Stage { emission, receipt, publication };
struct Writer;
// Called during configuration. An unset K4_TRACE_DIR or another topic disables the tap.
Writer *bind(std::string_view topic, Stage stage);
void append(Writer *, int64_t stamp_ns);
inline void tap(Writer *writer, int64_t sec, uint32_t nsec) {
  if (writer) append(writer, sec * 1000000000LL + nsec);
}
}
