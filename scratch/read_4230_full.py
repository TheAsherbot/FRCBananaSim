import json

with open(r'C:\Users\AsherJordan\.gemini\antigravity\brain\f8a679a8-258e-4718-8032-f77b555ae1b4\.system_generated\logs\transcript_full.jsonl', 'r', encoding='utf-8') as f:
    for idx, line in enumerate(f):
        if idx == 4229: # line 4230
            obj = json.loads(line)
            for tc in obj.get("tool_calls", []):
                print("Tool call:", tc.get("name"))
                params = tc.get("parameters", {})
                for k, v in params.items():
                    print(f"  {k}: {v}")
