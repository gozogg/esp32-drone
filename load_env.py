Import("env")
import os

project_dir = env["PROJECT_DIR"]
env_path = os.path.join(project_dir, ".env")
header_path = os.path.join(project_dir, "include", "secrets.h")

if not os.path.exists(env_path):
    print("WARNING: .env file not found")
else:
    lines = ["#pragma once", "// Auto-generated from .env. Do not edit or commit."]
    with open(env_path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            key = key.strip()
            value = value.strip().strip('"').strip("'")
            value = value.replace("\\", "\\\\").replace('"', '\\"')
            lines.append('#define %s "%s"' % (key, value))

    os.makedirs(os.path.dirname(header_path), exist_ok=True)
    with open(header_path, "w") as f:
        f.write("\n".join(lines) + "\n")