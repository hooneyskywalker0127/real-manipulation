#!/usr/bin/env python3
# A sentence -> the command line that runs the fetch pipeline. Prints the command; runs nothing.
#   python tools/sentence_to_cmd.py "Bring me the water bottle and the yellow-lidded container, and put them in the box."
#   -> BOX=1 HOME_POSE="-0.32 -2.55 174" bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"
#   python tools/sentence_to_cmd.py --check      the sentences below against the commands they must give
# A local LLM (Kakao Kanana 1.5 2.1B, MODEL=...) only says which scene-graph objects the sentence names, in the order named, and
# where they are to end up: with the person, in the box, or anywhere else (then nothing is run). The rest is
# fixed here: the object named first is taken with the right arm, the second with the left; the stand in front of
# the box is BOX_POSE (the box is not in the scene graph or the map).
# Added 2026-12-15, after the real runs of 12/04-12/08: those were started by typing the command itself.
import glob, json, os, re, sys

R = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
MODEL = os.environ.get("MODEL", "kakaocorp/kanana-1.5-2.1b-instruct-2505")
BOX_POSE = os.environ.get("BOX_POSE", "-0.32 -2.55 174")       # map x y yaw_deg, the 12/08 stand in front of the box


def names():
    """scene-graph object names (the same nodes tools/fetch_nav.py looks up) -> the English name C-RADIO is asked for, if any"""
    d = json.load(open(f"{R}/scene_graph_261202/dsg_tabletop_inventory.json"))
    out = {n["attributes"]["name"]: "" for n in d["nodes"]
           if n["layer"] == 2 and n["partition"] == 0 and 21 <= n["attributes"]["semantic_label"] <= 34}
    for f in glob.glob(f"{R}/config/aiw_nav/grasp_spot_*.json"):
        j = json.load(open(f))
        if j["name"] in out: out[j["name"]] = j["english_query"]
    return out


_llm = None
def ask(sentence, objs):
    global _llm
    if _llm is None:
        import torch
        from transformers import AutoModelForCausalLM, AutoTokenizer
        tok = AutoTokenizer.from_pretrained(MODEL)
        _llm = (tok, AutoModelForCausalLM.from_pretrained(MODEL, torch_dtype=torch.bfloat16, device_map="cuda"))
    tok, model = _llm
    lst = "\n".join(f"- {n}" + (f" (also called: {q})" if q and q.lower() != n.lower() else "") for n, q in objs.items())
    # three worked examples (objects that are not on the desk here) show the form: one pair for each thing the request
    # names, "UNKNOWN" for a thing that is not in the list, and where the objects are to end up
    rules = ('Reply {"objects": [{"said": ..., "name": ...}, ...], "to": "person" or "box" or "other"}.\n'
             '"objects": one pair for each object the request names, in the order named; add no others and leave none out. '
             '"said": the words the request uses for it. "name": its name copied character for character from the list, '
             'without the parenthesis, never translated; "UNKNOWN" if the list has no such thing (do not pick the most similar one).\n'
             '"to": where the objects are to end up. "person": brought or fetched to the person who asks. "box": put into '
             'the box. "other": anywhere else (back down where it was, a bin, a shelf...) or a request that is not about '
             "moving objects.")
    desk = "Objects on the desk:\n- Red Mug\n- 가위 (also called: Scissors)\n- Glue Stick\n\nRequest: "
    shots = [("Bring me the scissors and a fork.", '{"objects": [{"said": "the scissors", "name": "가위"}, {"said": "a fork", "name": "UNKNOWN"}], "to": "person"}'),
             ("빨간 머그컵 가져다 줘.", '{"objects": [{"said": "빨간 머그컵", "name": "Red Mug"}], "to": "person"}'),
             ("Put the glue stick and the mug in the box.", '{"objects": [{"said": "the glue stick", "name": "Glue Stick"}, {"said": "the mug", "name": "Red Mug"}], "to": "box"}')]
    msg = [{"role": "system", "content": "You turn a request to a robot into JSON. Reply with JSON only."}]
    for q, ans in shots:
        msg += [{"role": "user", "content": desk + q + "\n\n" + rules}, {"role": "assistant", "content": ans}]
    msg.append({"role": "user", "content": f"Objects on the desk:\n{lst}\n\nRequest: {sentence}\n\n" + rules})
    ids = tok.apply_chat_template(msg, add_generation_prompt=True, return_tensors="pt").to("cuda")
    out = tok.decode(model.generate(ids, max_new_tokens=200, do_sample=False)[0][ids.shape[1]:], skip_special_tokens=True)
    m = re.search(r"\{.*\}", out, re.S)
    try: return json.loads(m.group(0))
    except (AttributeError, ValueError): raise SystemExit(f"STOP: the model did not answer in JSON: {out!r}")


def command(sentence):
    objs = names()
    a = ask(sentence, objs)
    # the model's answer is not trusted: every name must be a scene-graph name (or that object's English name, which
    # the model sometimes copies instead), and there are one or two of them
    if a.get("to") not in ("person", "box"):
        raise SystemExit(f"STOP: this pipeline only brings objects to the person or puts two into the box; the model read something else ({a})")
    box = a["to"] == "box"
    key = {n.lower(): n for n in objs} | {q.lower(): n for n, q in objs.items() if q}
    pairs = a.get("objects", [])
    if not all(isinstance(o, dict) and "name" in o for o in pairs):
        raise SystemExit(f"STOP: the model did not give a name for each object ({a})")
    got = [key.get(str(o["name"]).split(" (")[0].strip().lower(), o["name"]) for o in pairs]   # "name (also called: ...)" copied whole
    bad = [o for o in got if o not in objs]
    if bad or not 1 <= len(got) <= 2 or len(set(got)) != len(got):
        raise SystemExit(f"STOP: cannot run this sentence (model said {a}); it needs one or two different objects from the scene graph")
    if len(got) == 1:
        if box: raise SystemExit("STOP: putting ONE object into the box is not a run this pipeline has (tools/fetch_two.sh BOX=1 takes two)")
        return f'SIDE=r bash tools/fetch_plan.sh "{got[0]}"'
    pre = f'BOX=1 HOME_POSE="{BOX_POSE}" ' if box else ""
    return f'{pre}bash tools/fetch_two.sh "{got[0]}:r" "{got[1]}:l"'


CHECK = [  # the first line is the 12/08 run: its sentence and the command that was typed that day (without the switches GO, SEND, SLOW...)
    ("Bring me the water bottle and the yellow-lidded container, and put them in the box.",
     'BOX=1 HOME_POSE="-0.32 -2.55 174" bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"'),
    ("Bring me the water bottle and the yellow-lidded container.", 'bash tools/fetch_two.sh "Water Bottle:r" "리챔:l"'),
    ("Bring me the yellow-lidded container and the water bottle.", 'bash tools/fetch_two.sh "리챔:r" "Water Bottle:l"'),
    ("Bring me the water bottle.", 'SIDE=r bash tools/fetch_plan.sh "Water Bottle"'),
    ("Could you get the Pringles and the tape measure and drop both in the box?",
     'BOX=1 HOME_POSE="-0.32 -2.55 174" bash tools/fetch_two.sh "Pringles Can:r" "Tape Measure:l"'),
    ("Fetch the blue spray bottle and the paper cup.", 'bash tools/fetch_two.sh "Blue Spray Bottle:r" "White Paper Cup:l"'),
    ("Bring me the hammer.", None),                                  # not in the scene graph -> must stop
    ("Bring me the water bottle, the pringles can and the tape measure.", None),   # three objects -> must stop
    ("Pick up the bottle on the desk and put it back down.", None),              # another task -> must stop
    ("Pick up the cardboard box on the desk and put it in the purple bin.", None),   # another task, and no such object
]

if __name__ == "__main__":
    if sys.argv[1:] == ["--check"]:
        ok = 0
        for s, want in CHECK:
            try: got = command(s)
            except SystemExit as e: got = None; why = str(e)
            ok += got == want
            print(("ok  " if got == want else "FAIL"), s, "\n     ->", got if got else why[:150], *([] if got == want else ["\n     wanted", want]))
        print(f"{ok}/{len(CHECK)}"); sys.exit(ok != len(CHECK))
    print(command(" ".join(sys.argv[1:])))
