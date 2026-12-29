import os
import re

base = r"C:\Users\Charlie\Documents\GitHub\Proton_Pulverizers_Prototype_Bot_2026-27\FtcRobotController\src\main\java\org\firstinspires\ftc\robotcontroller\external\samples"

count = 0
for root, dirs, files in os.walk(base):
    for fname in files:
        if not fname.endswith(".java"):
            continue
        fpath = os.path.join(root, fname)
        with open(fpath, "r", encoding="utf-8") as f:
            content = f.read()
        original = content

        # Fix: @Xxx(disabled = true)(name=...) -> @Xxx(disabled = true, name=...)
        content = re.sub(r'@Autonomous\(disabled = true\)\(', '@Autonomous(disabled = true, ', content)
        content = re.sub(r'@TeleOp\(disabled = true\)\(', '@TeleOp(disabled = true, ', content)

        if content != original:
            with open(fpath, "w", encoding="utf-8") as f:
                f.write(content)
            count += 1
            print(f"Fixed: {fname}")

print(f"\nTotal fixed: {count}")
