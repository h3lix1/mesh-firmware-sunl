// SPDX-License-Identifier: GPL-3.0-only
#pragma once
#ifdef LR2021_SLEEP_OFFLOAD
#include <stdint.h>

template <class T> class LR20x0Interface;
class LR2021;
class LR2021Sleep;

namespace lr2021offload
{
void attach(LR20x0Interface<LR2021> *driver);
bool supported();
bool active();
void setRequested(bool enabled);
void channelsChanged();
bool useDcdc();
void regulatorFailure();
void checkTx();
bool textOnly();
} // namespace lr2021offload
#endif
