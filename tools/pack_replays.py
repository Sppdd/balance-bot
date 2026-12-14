#!/usr/bin/env python3
"""Packs recordings made on QNX by tools/rec.sh (NAME.jsonl: "S <state json>", "A <base64 /ai
text>", "C <command>" lines) into docs/replays/NAME.json for the online demo.

Keeps the dashboard's /state at 20 Hz of QNX time (the plant's own clock, state.t), counts falls,
deadlines and restarts from the start of the recording, and keeps each change of the /ai text.

    python3 tools/pack_replays.py <folder with the .jsonl files>
"""
import base64, json, os, sys

SCENES = {  # name: (title, what to watch)
    'ai-load': ('A language model on every CPU',
                'Qwen2.5-0.5B starts on all 8 CPUs at priority 9 at 2 s. The balance loop at priority 40 '
                'preempts it each millisecond and keeps the robot up through four shoves.'),
    'wrong-priority': ('The wrong priority',
                       'Under the same AI load, the controller is demoted to 8 at 8 s, one below the AI job. '
                       'It never gets a CPU, deadlines are missed and the robot falls until it is restored at 15 s.'),
    'inheritance-off': ('Priority inheritance off',
                        'The controller stays at 40, but at 8 s its motor commands go to a service on a '
                        'fixed-priority channel at 5, below the AI job. The robot falls until inheritance is back at 15 s.'),
    'kill-controller': ('Kill the controller',
                        'The controller process is killed three times, the last under AI load. '
                        'The plant\'s supervisor restarts it each time and the robot stays up.'),
    'talk': ('Talk to it',
             'Three spoken-style commands go to the language model on the target. It answers with a place; '
             'the plant checks and clamps it, and the neural network drives there.'),
}
COUNTERS = ('falls', 'missed', 'on_time', 'restarts', 'trips')


def pack(path):
    frames, ai, cmds, base, last_t, last_ai = [], [], [], None, None, None
    t = 0.0
    for line in open(path, encoding='utf-8'):
        kind, _, rest = line.rstrip('\n').partition(' ')
        if kind == 'S':
            try:
                s = json.loads(rest)
            except ValueError:
                continue  # a reply cut short
            if base is None:
                base = {k: s[k] for k in COUNTERS + ('t',)}
            for k in COUNTERS:
                s[k] -= base[k]
            if not s['restarts']:
                s['restart_ms'] = -1  # a restart time from before the recording

            t = round(s['t'] - base['t'], 3)
            if last_t is None or t - last_t >= 0.05:
                s['t'] = t
                frames.append(s)
                last_t = t
        elif kind == 'A' and rest:
            text = base64.b64decode(rest).decode('utf-8', 'replace')
            if text != last_ai:
                ai.append([t, text])
                last_ai = text
        elif kind == 'C':
            cmds.append([t, rest])
    return frames, ai, cmds


def main(src):
    out = os.path.join(os.path.dirname(__file__), '..', 'docs', 'replays')
    os.makedirs(out, exist_ok=True)
    index = []
    for name, (title, note) in SCENES.items():
        frames, ai, cmds = pack(os.path.join(src, name + '.jsonl'))
        assert frames, name
        with open(os.path.join(out, name + '.json'), 'w') as f:
            json.dump({'title': title, 'note': note, 'frames': frames, 'ai': ai, 'cmds': cmds}, f, separators=(',', ':'))
        index.append({'name': name, 'title': title, 'seconds': frames[-1]['t']})
        print(f"{name}: {len(frames)} frames, {frames[-1]['t']:.1f} s, {len(ai)} AI texts, falls {frames[-1]['falls']}")
    with open(os.path.join(out, 'index.json'), 'w') as f:
        json.dump(index, f, indent=1)


if __name__ == '__main__':
    main(sys.argv[1])
