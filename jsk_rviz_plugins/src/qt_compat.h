// -*- mode: c++ -*-
/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2026, JSK Lab
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the JSK Lab nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/


#ifndef JSK_RVIZ_PLUGINS_QT_COMPAT_H_
#define JSK_RVIZ_PLUGINS_QT_COMPAT_H_

// Qt4 / Qt5 / Qt6 compatibility of jsk_rviz_plugins: rviz_common of lyrical
// and later links Qt6, which removed some APIs of Qt5.

#include <QtGlobal>

// QFontMetrics::width() is gone in Qt6, horizontalAdvance() is since Qt 5.11
#if QT_VERSION >= QT_VERSION_CHECK(5, 11, 0)
#define JSK_RVIZ_PLUGINS_TEXT_WIDTH(metrics, text) (metrics).horizontalAdvance(text)
#else
#define JSK_RVIZ_PLUGINS_TEXT_WIDTH(metrics, text) (metrics).width(text)
#endif

// QSignalMapper::mapped(int) is gone in Qt6, mappedInt(int) is since Qt 5.15;
// SIGNAL() of a missing signal only warns at run time, and the buttons do nothing
#if QT_VERSION >= QT_VERSION_CHECK(5, 15, 0)
#define JSK_RVIZ_PLUGINS_SIGNAL_MAPPED_INT SIGNAL(mappedInt(int))
#else
#define JSK_RVIZ_PLUGINS_SIGNAL_MAPPED_INT SIGNAL(mapped(int))
#endif

#endif  // JSK_RVIZ_PLUGINS_QT_COMPAT_H_
