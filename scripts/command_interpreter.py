#!/usr/bin/env python3

import argparse
import json
import os
from pathlib import Path
import re
import sys
import unicodedata
import urllib.error
import urllib.request


ALLOWED_ACTIONS = ("go_to_object", "stop")
ALLOWED_OBJECTS = ("cube", "door")
ALLOWED_COLORS = ("blue", "red", "green")

LLM_SYSTEM_PROMPT = """
Sen bir ROS 2 mobil robot komut yorumlayicisisin.
Gorevin kullanicinin Turkce veya Ingilizce komutunu sadece su JSON semasina
cevirmektir:

{
  "action": "go_to_object" | "stop" | null,
  "object": "cube" | "door" | null,
  "color": "blue" | "red" | "green" | null
}

Kurallar:
- Sadece JSON nesnesi dondur, aciklama yazma.
- Renkli kup, kutu, yuk, hedef veya nesne komutlari icin object "cube" kullan.
- Kapi, gecit veya gate komutlari icin object "door" kullan.
- Mavi -> blue, kirmizi -> red, yesil -> green.
- Dur, bekle, iptal et, oldugun yerde kal gibi komutlarda action "stop" kullan.
- Bilinmeyen veya desteklenmeyen komutlarda ilgili alanlari null birak.
""".strip()


COLOR_ALIASES = {
    "blue": ("mavi", "blue"),
    "red": ("kirmizi", "red"),
    "green": ("yesil", "green"),
}

OBJECT_ALIASES = {
    "cube": (
        "kup",
        "kupu",
        "kupun",
        "kupunun",
        "cube",
        "box",
        "kutu",
        "kutuyu",
        "kutunun",
        "yuk",
        "yuku",
        "yukun",
        "nesne",
        "nesneyi",
        "hedef",
        "hedefi",
    ),
    "door": (
        "kapi",
        "kapisi",
        "kapinin",
        "kapiya",
        "kapiyi",
        "gate",
        "door",
        "gecit",
    ),
}

ACTION_ALIASES = {
    "go_to_object": (
        "git",
        "gitmek",
        "bul",
        "yaklas",
        "yaklasmak",
        "yanina",
        "yakinina",
        "onune",
        "ilerle",
        "gitmesini",
        "ulas",
        "ulasmaya",
    ),
    "stop": (
        "dur",
        "bekle",
        "durdur",
        "iptal",
        "kal",
        "kes",
    ),
}

ACTION_VALUE_ALIASES = {
    "go_to_object": (
        "go_to_object",
        "go",
        "goto",
        "navigate",
        "navigate_to",
        "move",
        "find",
        "approach",
        "git",
        "bul",
        "yaklas",
        "ilerle",
    ),
    "stop": (
        "stop",
        "cancel",
        "wait",
        "hold",
        "dur",
        "bekle",
        "iptal",
        "durdur",
    ),
}

STOP_PHRASES = (
    "oldugun yerde kal",
    "hedefi iptal et",
    "gorevi iptal et",
    "robotu durdur",
    "hareketi durdur",
)


class LLMInterpreterError(Exception):
    def __init__(self, code, detail):
        super().__init__(detail)
        self.code = code
        self.detail = detail


def parse_env_value(value):
    value = value.strip()
    if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
        value = value[1:-1]
    return value


def find_env_file():
    explicit_path = os.getenv("SMART_ROBOT_ENV_FILE")
    if explicit_path:
        path = Path(explicit_path).expanduser()
        return path if path.exists() else None

    candidates = []
    cwd = Path.cwd()
    candidates.extend([cwd, *cwd.parents])

    source_path = Path(__file__).resolve()
    candidates.extend(source_path.parents)

    seen = set()
    for directory in candidates:
        if directory in seen:
            continue
        seen.add(directory)

        path = directory / ".env"
        if path.exists():
            return path

    return None


def load_env_file():
    path = find_env_file()
    if path is None:
        return None

    try:
        lines = path.read_text(encoding="utf-8").splitlines()
    except OSError:
        return None

    for line in lines:
        line = line.strip()
        if not line or line.startswith("#"):
            continue

        if line.startswith("export "):
            line = line[len("export "):].strip()

        if "=" not in line:
            continue

        key, value = line.split("=", 1)
        key = key.strip()
        if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key):
            continue

        os.environ.setdefault(key, parse_env_value(value))

    return path


def normalize_text(text):
    replacements = str.maketrans({
        "ç": "c",
        "ğ": "g",
        "ı": "i",
        "ö": "o",
        "ş": "s",
        "ü": "u",
        "Ç": "c",
        "Ğ": "g",
        "İ": "i",
        "I": "i",
        "Ö": "o",
        "Ş": "s",
        "Ü": "u",
    })
    normalized = text.translate(replacements).lower()
    normalized = unicodedata.normalize("NFKD", normalized)
    normalized = "".join(ch for ch in normalized if not unicodedata.combining(ch))
    normalized = re.sub(r"[^a-z0-9_ ]+", " ", normalized)
    return re.sub(r"\s+", " ", normalized).strip()


def canonical_from_alias(value, aliases_by_value):
    if value is None:
        return None

    normalized = normalize_text(str(value))
    if not normalized:
        return None

    for canonical, aliases in aliases_by_value.items():
        if normalized == canonical or normalized in aliases:
            return canonical

    return None


def find_first_alias(normalized_text, aliases_by_value):
    words = set(normalized_text.split())
    for value, aliases in aliases_by_value.items():
        for alias in aliases:
            if alias in words:
                return value
    return None


def infer_action(normalized_text):
    if any(phrase in normalized_text for phrase in STOP_PHRASES):
        return "stop"
    return find_first_alias(normalized_text, ACTION_ALIASES)


def build_task(
    command_text,
    normalized,
    action,
    object_type,
    color,
    errors,
    interpreter="rule_based",
):
    task = {
        "raw_text": command_text,
        "normalized_text": normalized,
        "action": action,
        "object": object_type,
        "color": color,
        "errors": errors,
        "interpreter": interpreter,
    }

    if object_type == "cube" and color in ALLOWED_COLORS:
        task["target_id"] = f"{color}_cube"
    elif object_type == "door":
        task["target_id"] = "gate"

    return task


def parse_command(command_text):
    normalized = normalize_text(command_text)
    action = infer_action(normalized)
    object_type = find_first_alias(normalized, OBJECT_ALIASES)
    color = find_first_alias(normalized, COLOR_ALIASES)

    if action == "stop":
        object_type = None
        color = None

    if action == "go_to_object" and object_type is None and color is not None:
        object_type = "cube"

    errors = []
    if not normalized:
        errors.append("empty_command")
    if action is None:
        errors.append("unknown_action")
    if action == "go_to_object" and object_type is None:
        errors.append("unknown_object")
    if object_type == "cube" and color is None:
        errors.append("missing_color")

    return build_task(command_text, normalized, action, object_type, color, errors)


def validate_llm_task(command_text, candidate, interpreter):
    normalized = normalize_text(command_text)
    errors = []

    if not isinstance(candidate, dict):
        return build_task(
            command_text,
            normalized,
            None,
            None,
            None,
            ["invalid_llm_json"],
            interpreter,
        )

    action = canonical_from_alias(candidate.get("action"), ACTION_VALUE_ALIASES)
    object_type = canonical_from_alias(candidate.get("object"), OBJECT_ALIASES)
    color = canonical_from_alias(candidate.get("color"), COLOR_ALIASES)

    if not normalized:
        errors.append("empty_command")
    if action not in ALLOWED_ACTIONS:
        errors.append("unknown_action")
        action = None

    if action == "stop":
        object_type = None
        color = None
    elif action == "go_to_object":
        if object_type not in ALLOWED_OBJECTS:
            errors.append("unknown_object")
            object_type = None

        if object_type == "cube":
            if color is None:
                errors.append("missing_color")
            elif color not in ALLOWED_COLORS:
                errors.append("unknown_color")
                color = None
        elif object_type == "door":
            color = None

    return build_task(
        command_text,
        normalized,
        action,
        object_type,
        color,
        errors,
        interpreter,
    )


def extract_json_object(text):
    if not isinstance(text, str):
        raise LLMInterpreterError("empty_llm_response", "LLM response is not text")

    start = text.find("{")
    end = text.rfind("}")
    if start == -1 or end == -1 or end <= start:
        raise LLMInterpreterError("invalid_llm_json", "LLM response has no JSON object")

    try:
        return json.loads(text[start:end + 1])
    except json.JSONDecodeError as exc:
        raise LLMInterpreterError("invalid_llm_json", str(exc)) from exc


def get_llm_config():
    api = os.getenv("SMART_ROBOT_LLM_API", "openai_compatible").strip().lower()
    url = os.getenv("SMART_ROBOT_LLM_URL", "").strip()
    model = os.getenv("SMART_ROBOT_LLM_MODEL", "").strip()
    api_key = os.getenv("SMART_ROBOT_LLM_API_KEY", "").strip()

    if api == "ollama":
        url = url or "http://localhost:11434/api/chat"
        model = model or "llama3.2:3b"

    if not url:
        raise LLMInterpreterError("missing_llm_url", "SMART_ROBOT_LLM_URL is empty")
    if not model:
        raise LLMInterpreterError("missing_llm_model", "SMART_ROBOT_LLM_MODEL is empty")

    try:
        timeout = float(os.getenv("SMART_ROBOT_LLM_TIMEOUT", "8.0"))
    except ValueError as exc:
        raise LLMInterpreterError("invalid_llm_timeout", str(exc)) from exc

    return {
        "api": api,
        "url": url,
        "model": model,
        "api_key": api_key,
        "timeout": timeout,
    }


def build_llm_request(config, command_text):
    messages = [
        {"role": "system", "content": LLM_SYSTEM_PROMPT},
        {"role": "user", "content": command_text},
    ]

    if config["api"] == "ollama":
        return {
            "model": config["model"],
            "messages": messages,
            "stream": False,
            "format": "json",
            "options": {
                "temperature": 0,
            },
        }

    return {
        "model": config["model"],
        "messages": messages,
        "temperature": 0,
        "response_format": {"type": "json_object"},
    }


def read_llm_content(config, response_payload):
    if not isinstance(response_payload, dict):
        raise LLMInterpreterError("invalid_llm_response", "Response is not a JSON object")

    if config["api"] == "ollama":
        message = response_payload.get("message", {})
        if isinstance(message, dict):
            content = message.get("content")
            if content:
                return content
        raise LLMInterpreterError("invalid_llm_response", "Ollama message.content missing")

    choices = response_payload.get("choices", [])
    if not choices or not isinstance(choices, list):
        raise LLMInterpreterError("invalid_llm_response", "choices missing")

    first_choice = choices[0]
    if not isinstance(first_choice, dict):
        raise LLMInterpreterError("invalid_llm_response", "choice is not an object")

    message = first_choice.get("message", {})
    if isinstance(message, dict) and message.get("content"):
        return message["content"]

    raise LLMInterpreterError("invalid_llm_response", "message.content missing")


def request_llm_task(command_text):
    config = get_llm_config()
    payload = build_llm_request(config, command_text)
    headers = {
        "Content-Type": "application/json",
        "Accept": "application/json",
    }
    if config["api_key"]:
        headers["Authorization"] = f"Bearer {config['api_key']}"

    data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
    request = urllib.request.Request(config["url"], data=data, headers=headers)

    try:
        with urllib.request.urlopen(request, timeout=config["timeout"]) as response:
            response_text = response.read().decode("utf-8")
    except urllib.error.HTTPError as exc:
        raise LLMInterpreterError("llm_http_error", f"HTTP {exc.code}") from exc
    except urllib.error.URLError as exc:
        raise LLMInterpreterError("llm_request_failed", str(exc.reason)) from exc
    except TimeoutError as exc:
        raise LLMInterpreterError("llm_timeout", str(exc)) from exc

    try:
        response_payload = json.loads(response_text)
    except json.JSONDecodeError as exc:
        raise LLMInterpreterError("invalid_llm_response", str(exc)) from exc

    content = read_llm_content(config, response_payload)
    candidate = extract_json_object(content)
    return validate_llm_task(command_text, candidate, f"llm_{config['api']}")


def fallback_task(command_text, llm_error=None, llm_task=None):
    task = parse_command(command_text)
    task["interpreter"] = "hybrid_rule_fallback"

    if llm_error is not None:
        task["llm_error"] = {
            "code": llm_error.code,
            "detail": llm_error.detail,
        }
    elif llm_task is not None:
        task["llm_errors"] = llm_task.get("errors", [])

    return task


def interpret_command(command_text, provider="rule"):
    provider = (provider or "rule").strip().lower()
    if provider == "rule":
        return parse_command(command_text)

    if provider == "llm":
        try:
            return request_llm_task(command_text)
        except LLMInterpreterError as exc:
            task = build_task(
                command_text,
                normalize_text(command_text),
                None,
                None,
                None,
                [exc.code],
                "llm_error",
            )
            task["llm_error"] = exc.detail
            return task

    if provider == "hybrid":
        try:
            task = request_llm_task(command_text)
        except LLMInterpreterError as exc:
            return fallback_task(command_text, llm_error=exc)

        if task["errors"]:
            return fallback_task(command_text, llm_task=task)

        task["interpreter"] = "hybrid_llm"
        return task

    task = parse_command(command_text)
    task["errors"].append("unsupported_interpreter_provider")
    task["requested_interpreter"] = provider
    return task


def main(argv=None):
    argv = argv if argv is not None else sys.argv
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--provider",
        default=os.getenv("SMART_ROBOT_COMMAND_INTERPRETER", "rule"),
        help="rule, hybrid veya llm",
    )
    parser.add_argument("command", nargs=argparse.REMAINDER)
    args = parser.parse_args(argv[1:])

    command = " ".join(args.command).strip()
    if not command:
        parser.print_usage(sys.stderr)
        return 2

    print(
        json.dumps(
            interpret_command(command, args.provider),
            ensure_ascii=False,
            indent=2,
        )
    )
    return 0


load_env_file()


if __name__ == "__main__":
    raise SystemExit(main())
