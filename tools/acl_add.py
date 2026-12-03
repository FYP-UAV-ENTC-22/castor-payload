import json
p = "/run/castor/zenoh-bridge.json5"
c = json.load(open(p))
c["access_control"] = {
    "enabled": True, "default_permission": "allow",
    "rules": [{"id": "payload_no_forward", "messages": ["put"], "flows": ["egress"],
               "permission": "deny", "key_exprs": ["payload/**"]}],
    "subjects": [{"id": "wifi", "interfaces": ["wlan0"]}],
    "policies": [{"rules": ["payload_no_forward"], "subjects": ["wifi"]}],
}
json.dump(c, open(p, "w"), indent=2)
print("acl added, listen:", c["listen"]["endpoints"])
