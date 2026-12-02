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


from abc import ABC, abstractmethod
from typing import TypeVar


class InterfaceConfig(ABC):
    @abstractmethod
    def toJSON(self) -> dict:
        pass

    @abstractmethod
    def valid(self) -> bool:
        pass

    @classmethod
    @abstractmethod
    def FromJSON(cls, data: dict):
        pass

    @classmethod
    def Default(cls):
        return None

C = TypeVar("C", bound=InterfaceConfig)
