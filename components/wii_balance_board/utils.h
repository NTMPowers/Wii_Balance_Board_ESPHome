// SPDX-License-Identifier: AGPL-3.0-only

#pragma once

template<class... Ts> struct overloaded : Ts... { using Ts::operator()...; };
