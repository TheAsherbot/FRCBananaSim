import json

with open(r'C:\Users\AsherJordan\.gemini\antigravity\brain\f8a679a8-258e-4718-8032-f77b555ae1b4\.system_generated\logs\transcript.jsonl', 'r', encoding='utf-8') as f:
    for idx, line in enumerate(f):
        if idx == 4264: # line 4265
            obj = json.loads(line)
            print(obj.get("content", ""))
