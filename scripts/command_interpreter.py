#!/usr/bin/env python3

import json
import re
import sys
import unicodedata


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

STOP_PHRASES = (
    "oldugun yerde kal",
    "hedefi iptal et",
    "gorevi iptal et",
    "robotu durdur",
    "hareketi durdur",
)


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


def build_task(command_text, normalized, action, object_type, color, errors):
    task = {
        "raw_text": command_text,
        "normalized_text": normalized,
        "action": action,
        "object": object_type,
        "color": color,
        "errors": errors,
        "interpreter": "rule_based",
    }

    if object_type == "cube" and color:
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


def interpret_command(command_text, provider="rule"):
    if provider != "rule":
        task = parse_command(command_text)
        task["errors"].append("unsupported_interpreter_provider")
        task["requested_interpreter"] = provider
        return task

    return parse_command(command_text)


def main(argv=None):
    argv = argv if argv is not None else sys.argv
    command = " ".join(argv[1:]).strip()
    if not command:
        print("Usage: command_interpreter.py '<command>'", file=sys.stderr)
        return 2

    print(json.dumps(interpret_command(command), ensure_ascii=False, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
