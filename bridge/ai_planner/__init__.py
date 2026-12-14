"""ReflexGuard real-AI planner package (stdlib only).

An untrusted open-weight model (served by llama.cpp's OpenAI-compatible server) proposes
motion plans; this package turns them into signed RGP1 proposals on the PLANNER channel.
It never clamps anything safety-related: that is the job of the isolated guard
(rg_guardd on QNX, or the Python reference monitor as a mock).

Modules:
  llm_client  OpenAI-compatible /v1/chat/completions client (urllib)
  prompts     product system prompt, operator task message, output JSON schema
  planner     AIPlanner (LLM -> Plan), Executor (100 Hz tracking), ProposalSender
              (planner-key-only signing), guard back-ends (qnx / mock / none)
  fake_llm    in-process fake OpenAI-compatible server for tests and --fake-llm
"""
import os
import sys

_BRIDGE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if _BRIDGE_DIR not in sys.path:
    sys.path.insert(0, _BRIDGE_DIR)

REPO_ROOT = os.path.dirname(_BRIDGE_DIR)
