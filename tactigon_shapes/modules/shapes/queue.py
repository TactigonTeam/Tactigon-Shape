#********************************************************************************
# Copyright (c) 2025 Next Industries s.r.l.
#
# This program and the accompanying materials are made available under the
# terms of the Apache 2.0 which is available at http://www.apache.org/licenses/LICENSE-2.0
#
# SPDX-License-Identifier: Apache-2.0
#
# Project Name:
# Tactigon Soul - Shape
# 
# Release date: 30/09/2025
# Release version: 1.0
#
# Contributors:
# - Massimiliano Bellino
# - Stefano Barbareschi
#********************************************************************************/


from queue import Queue
from typing import Any

from tactigon_shapes.modules.shapes.models import DebugMessage


class LoggingQueue(Queue):
    def debug(self, msg: str):
        self.put_nowait(DebugMessage.Debug(msg))

    def info(self, msg: str):
        self.put_nowait(DebugMessage.Info(msg))

    def warning(self, msg: str):
        self.put_nowait(DebugMessage.Warning(msg))

    def error(self, msg: str):
        self.put_nowait(DebugMessage.Error(msg))

    def prompt(self, msg: Any):
        self.put_nowait(DebugMessage.Prompt(msg))
