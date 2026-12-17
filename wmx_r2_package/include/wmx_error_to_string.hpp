// Copyright 2026 Movensys Corporation.
// Licensed under the MIT License. See LICENSE.txt for details.

#ifndef WMX_ERROR_TO_STRING_HPP_
#define WMX_ERROR_TO_STRING_HPP_

#include <string>

namespace wmx_r2_package
{
template<typename Api>
std::string errorToString(int err)
{
  char errString[256] = {};
  const int result = Api::ErrorToString(err, errString, sizeof(errString));
  if (result != 0 || errString[0] == '\0') {
    return "Unknown WMX error";
  }
  errString[sizeof(errString) - 1] = '\0';
  return errString;
}
}  // namespace wmx_r2_package

#endif  // WMX_ERROR_TO_STRING_HPP_
