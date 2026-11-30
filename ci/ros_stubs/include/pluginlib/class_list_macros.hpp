#pragma once
#include <type_traits>
#define PLUGINLIB_EXPORT_CLASS(C, B) static_assert(std::is_base_of<B, C>::value && !std::is_abstract<C>::value, "plugin");
