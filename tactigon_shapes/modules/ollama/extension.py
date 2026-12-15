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

from pathlib import Path
import json
import logging
import requests
import httpx
import time

from typing import Generator, Any

from tactigon_shapes.extensions.extension import Extension
from tactigon_shapes.modules.ollama.models import (
    OllamaConfig,
    LLMChatResponse, LLMModelPullRequest, 
    LLMModelPullResponse, LLMModelRequest, LLMModelShowRequest,
    LLMPromptRequest, LLMChatRequest, LLMPromptResponse, LLMMessageRole
)

NUM_RETRIES = 3
APPLICATION_JSON = 'application/json'
HEADERS = {
    "accept": APPLICATION_JSON,
}

class Ollama(Extension[OllamaConfig]):
    """Ollama interface. Configured per Shape through `configure`, cleaned with `reset`."""
    _config: OllamaConfig | None
    _version: str | None
    _model_list: list[LLMModelRequest]

    def __init__(self, config: OllamaConfig | None = None):
        self._config = None
        self._version = None
        self._model_list = []
        super().__init__(config)

    def configure(self, config: OllamaConfig | None = None):
        if config is None:
            return

        self._config = config
        self._version = None
        self._model_list = []

        retries = 0
        while retries < NUM_RETRIES:
            self._version = self.get_version()
            if self._version is not None:
                break
            
            self._logger.warning("Retrying Ollama connection")
            time.sleep(0.5)
            retries += 1

        if self._version is None:
            self._logger.error("Failed to connect to Ollama")
            return
        self.get_models()

    def reset(self):
        self._config = None
        self._version = None
        self._model_list = []

    @property
    def config(self) -> OllamaConfig | None:
        return self._config

    @property
    def url(self):
        base = self._config.url if self._config else ""
        return f"{base if base.endswith('/') else base + '/'}api"
    
    @property
    def connected(self) -> bool:
        return self._version is not None
    
    @property
    def models(self) -> list[LLMModelRequest]:
        return self._model_list
    
    @property
    def model(self) -> str:
        return self._config.model if self._config else ""

    @staticmethod
    def get_shape_blocks():
        return dict(
            roles=[(role.name, role.value) for role in LLMMessageRole]
        )
    
    def get_version(self) -> str | None:
        resp = self._get("version")

        return resp.get("version", None)
    
    def get_models(self):
        resp = self._get("tags")

        models_resp = resp.get("models", None)
        self._model_list = []
        
        if models_resp:
            self._model_list = [LLMModelRequest.FromJSON(m) for m in models_resp]

    def find_model(self, model_name: str) -> LLMModelRequest | None:
        return next((m for m in self._model_list if m.name == model_name), None)

    def show_model(self, model_name: str) -> LLMModelShowRequest | None:
        response_json = {}
        try:
            res = self._post("show", dict(model=model_name))
            response_json = res.json()
        except Exception as e:
            self._logger.error(e)
            return None

        if response_json.get("error", False):
            self._logger.error(response_json.get("error"))
            return None
        
        return LLMModelShowRequest.FromJSON(response_json)

    def pull_model(self, model_name: str) -> Generator[LLMModelPullResponse, Any, None]:
        try:
            with self._stream("pull", LLMModelPullRequest(model_name).toJSON()) as res:
                for line in res.iter_lines():
                    llm_model_pull_response = LLMModelPullResponse.FromJSON(json.loads(line))
                    self._logger.debug("Response line: %s", llm_model_pull_response)
                    yield llm_model_pull_response

        except Exception as e:
            self._logger.error(e)
            return None
        
        self.get_models()

        return

    def remove_model(self, model_name: str) -> bool:
        return self._delete("delete", dict(model=model_name)) == 200

    def prompt(self, prompt: LLMPromptRequest) -> Generator[str, Any, None]:
        if not self.find_model(prompt.model):
            self.pull_model(prompt.model)

        self._logger.info("Sending prompt %s", prompt)
        try:
            with self._stream("generate", prompt.to_dict()) as res:
                for line in res.iter_lines():
                    llm_prompt_response = LLMPromptResponse.FromJSON(json.loads(line))
                    self._logger.debug("Response line: %s", llm_prompt_response)
                    yield llm_prompt_response.toText()
                
        except Exception as e:
            self._logger.error(e)
            return None

        return
    
    def chat(self, chat: LLMChatRequest) -> Generator[LLMChatResponse, Any, None]:
        if not self.find_model(chat.model):
            self.pull_model(chat.model)

        self._logger.info("Sending chat %s", chat)
        try:
            with self._stream("chat", chat.toJSON()) as res:
                for line in res.iter_lines():
                    llm_chat_response = LLMChatResponse.FromJSON(json.loads(line))
                    self._logger.debug("Response: %s", llm_chat_response)
                    yield llm_chat_response
        except Exception as e:
            self._logger.error(e)
            return None

        return

    def _get(self, path: str) -> dict:
        url = f"{self.url}/{path}"

        try:
            res = httpx.get(url, headers=HEADERS)
            return res.json()
        except Exception as e:
            self._logger.error(e)

        return {}
    
    def _post(self, path: str, payload: dict):
        url = f"{self.url}/{path}"
        return httpx.post(url, headers=HEADERS, json=payload, timeout=None)

    def _stream(self, path: str, payload: dict):
        url = f"{self.url}/{path}"
        return httpx.stream("POST", url, headers=HEADERS, json=payload, timeout=60)
    
    def _delete(self, path: str, payload: dict) -> int:
        url = f"{self.url}/{path}"

        try:
            res = requests.delete(url, headers=HEADERS, json=payload)
            return res.status_code
        except Exception as e:
            self._logger.error(e)

        return 500
