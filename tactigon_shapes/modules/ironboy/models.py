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

from tactigon_ironboy import IronBoyConfig

from tactigon_shapes.interfaces.interface_config import InterfaceConfig

class IronBoyConfigWrapper(IronBoyConfig, InterfaceConfig):
    def valid(self) -> bool:
        return bool(self.address and self.name)