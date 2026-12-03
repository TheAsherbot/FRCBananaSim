import json

with open(r'C:\Users\AsherJordan\.gemini\antigravity\brain\f8a679a8-258e-4718-8032-f77b555ae1b4\.system_generated\logs\transcript.jsonl', 'r', encoding='utf-8') as f:
    for idx, line in enumerate(f):
        if idx in [4232, 4233, 4234]:
            obj = json.loads(line)
            print(f"--- Line {idx+1} ---")
            print("Content:", obj.get("content", "")[:500])
