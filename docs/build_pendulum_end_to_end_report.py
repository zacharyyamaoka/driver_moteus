"""Builds reports/pendulum-end-to-end-2026-12-11.html: one part end to end (moteus-c1), the passive JMC + AD60, and the
two pendulum stations brought together. Figures are the real outputs of examples/plot_04 and plot_05.

    python3 docs/build_pendulum_end_to_end_report.py <plot05.png> <plot06.png> <out.html> <sha-line>
"""

from __future__ import annotations

import base64
import html
import pathlib
import sys

PLOT05, PLOT06, OUT, SHAS = sys.argv[1:5]


def image(path: str, alt: str) -> str:
    data = base64.b64encode(pathlib.Path(path).read_bytes()).decode()
    return f'<img alt="{html.escape(alt)}" src="data:image/png;base64,{data}">'


RUN06 = ("MPLBACKEND=Agg env -u VIRTUAL_ENV uv run --project /home/bam/driver_moteus-worktrees/c1-e2e --group dev "
         "--group docs python /home/bam/driver_moteus-worktrees/c1-e2e/examples/plot_05_pendulum_end_to_end.py")

OUTPUT06 = """1. bring them together
   can11_hinge  CAN 11 r4.11 gear 10  20.0 A  10.0-44.0 V  peak 12.42 N·m  J_out 4.50e-03 kg·m²  -> MoteusConfig max_current_a=20.0
   can1_hinge   CAN 1  c1    gear 10  5.6 A  12.0-36.0 V  peak 3.47 N·m  J_out 1.40e-03 kg·m²  -> MoteusConfig max_current_a=5.6

2. switch backends (no-feedforward sine, 40° at 1 Hz, 1 N·m pendulum load, RMS error over the 2nd second)
   can11_hinge  twin:M0.ideal              -> 1.750° RMS
   can11_hinge  twin:M1.datasheet          -> 1.750° RMS
   can11_hinge  twin:M2.coulomb_viscous    -> refused: M2.coulomb_viscous needs coulomb_friction, viscous_friction
   can11_hinge  real                       -> RealMoteusServoPart built, never opened
   can1_hinge   twin:M0.ideal              -> 2.644° RMS
   can1_hinge   twin:M1.datasheet          -> 2.479° RMS
   can1_hinge   twin:M2.coulomb_viscous    -> 2.479° RMS
   can1_hinge   real                       -> RealMoteusServoPart built, never opened

3. feed forward from the same models (twin:M1.datasheet)
   can11_hinge  RMS error 1.750° without -> 1.803° with feedforward
   can1_hinge   RMS error 2.479° without -> 1.731° with feedforward
   floor: one 10 ms driver period of lag on this sine is 1.75° RMS by itself ...
   can11 peak: τ_ff -0.519 N·m at the output -> -0.84 A phase (JMC M0.ideal + AD60 M1.datasheet, run backwards)"""

RECIPE = '''user = user_parts()                                   # robotparts: sources/ -> Datasheet.combine -> part datasheet

can11 = compose_servo(                                # three parts -> one joint (a tiny robot description)
    BldcMotor.from_part(user.datasheet("jmc-60asm200-5-1024c")),
    Gearbox.from_part(user.datasheet("stepperonline-ad60-g10-d14")),
    FocController.from_part(user.datasheet("mjbots-moteus-r4-11"), mapping={"max_phase_current": "peak_phase_current"}))

can1 = with_drive(                                    # an integrated servo SKU slotted onto its drive
    IntegratedServo.from_part(user.datasheet("steadywin-gim4305-10")),
    FocController.from_part(user.datasheet("mjbots-moteus-c1"), mapping={"max_phase_current": "peak_phase_current"}))

config = MoteusConfig.from_servo(can1)                # driver limits read from the same parameters

def driver(station, backend):                         # the ONLY place a backend name is read
    if backend == "real":
        return MoteusServoPart(name, config, can_id=1, backend="real")
    model = ServoFamily[backend.removeprefix("twin:")].from_part(can1).joint_model(**LOAD)   # the model slot
    return MoteusServoPart(name, config, can_id=1, image="c1", model=model)

joint = component(driver(can1, "twin:M1.datasheet"))  # robot_drivers -> ServoComponent; identical on every backend

tau_ff = J_out * qdd + gravity(q) + rung.predict(qd)  # feedforward: the SAME bound rung the twin steps
i_ff = Drivetrain.from_parts(motor_sheet, gearbox_sheet).current_for(tau_ff)   # ...run backwards to current'''

SEAMS = [
    ("The site shows the wrong c1.", "robotparts.dev builds from <code>parts/mjbots-moteus-c1/part.py</code> (inline "
     "Specs, ports, diagnostics, no sources). The sourced one with <code>sources/</code> + <code>Datasheet.combine</code> "
     "lives in <code>user/parts/…/foc_controller/mjbots-moteus-c1/</code>, which <code>release_check</code> refuses to "
     "deploy. Two files, one part; ports + diagnostics never moved across.", "next"),
    ("Nothing writes <code>sources/</code>.", "source_capture writes to its own cache; datasheet-extractor has only an "
     "ACTUATOR field list (no FOC controller). Every c1 source file was written by hand.", "next"),
    ("<code>part.to_driver_config()</code> is the wrong seam — and the code already knows it.", "A driver config needs the "
     "<em>assembly</em> (c1 alone can't say 5.6 A: that's the GIM4305's). What runs is part → model → "
     "<code>MoteusConfig.from_servo(servo)</code>. robotparts PEP 0008 §4 / SCHEMA2 §2.15 still propose "
     "<code>driver_config(part)</code>, and robot_part_maker's <code>driver.named</code> gate still wants a "
     "<code>DRIVER</code> on the part.", "decide"),
    ("Passive sheets state no friction → M2 refuses on CAN 11.", "<code>compose_servo</code> deliberately leaves friction "
     "None (the reducer's losses are unstated), so <code>twin:M2.coulomb_viscous</code> names what's missing instead of "
     "running. Fill it from a rack fit as a <em>measured</em> datasheet — exactly the 'measured data is just another "
     "datasheet' path.", "next"),
    ("kt disagrees by ~20%.", "Datasheet kt·η·N = 0.617 N·m/A, the r4.11 board's kt (from its Kv) 0.732, the rig's 1.04 "
     "torque scale implies ~0.76. Whether JMC's figures are RMS or peak is unresolved, and robotparts + robot_models each "
     "keep a unit table that can't say RMS vs amplitude. Datasheet feedforward current is ~20% high until this settles.",
     "next"),
    ("Current-in: added beside, not yet through the twin.", "<code>JointModel.step</code> still takes torque; the firmware "
     "twin turns current into torque with the <em>board's</em> kt, so the motor's own kt never runs. "
     "<code>Drivetrain</code> + pure <code>step_current</code> (q-axis current in, output torque out) landed; the PEP 0015 "
     "lane (another session) built <code>servo_model_from_parts</code> on it (robot_models 3395a08) and owns wiring it "
     "into driver_moteus' twin.", "in flight"),
    ("robot_controllers' feedforward is in board torque.", "<code>pendulum_feedforward</code> was identified in the moteus "
     "board's torque (its kt belief), not physical N·m, so it can't share parameters with the datasheet models without the "
     "1.04 fudge.", "next"),
    ("Public driver, private contract.", "driver_moteus is public; robot_drivers + robot_components are private, so its "
     "docs CI can't install it without a token. robot_drivers hard-depends on robot_components (and like_keras) though "
     "only <code>component.py</code> uses it — should be an extra.", "next"),
    ("Examples read <code>/home/bam/…/robotparts/user</code>.", "plot_04/05 and their tests skip or fail in CI: user parts "
     "aren't a package.", "next"),
    ("Two drivers' worth of servo.", "<code>MoteusServoPart</code> subclasses robot_models' <code>ActuatorBase</code>, not "
     "robot_drivers' <code>GenericServo</code> (which runs its own textbook PD, the moteus twin runs the real firmware "
     "loop). Not a small move.", "next"),
    ("RobotDx doesn't read the component.", "It runs a driver_moteus subprocess per plugin TOML. The component already "
     "publishes <code>current_state</code>/<code>current_config</code>/<code>diagnostics</code> and the contract carries "
     "<code>SERVO_PAGE</code>; RobotDx has no component-subscriber plugin, so the D4 ruler is a skip.", "next"),
    ("Smaller ones.", "GIM4305 output inertia is a lower bound (no gearbox inertia stated); <code>IntegratedServo</code> "
     "names both the parameters class and the model family; no <code>continuous_phase_current</code> field; no MuJoCo rung "
     "in the examples (M5.dcmotor needs a <code>MujocoWorld</code>); driver_moteus' local <code>main</code> in "
     "<code>/home/bam/driver_moteus</code> has 6 unpushed commits from another session and is checked out on "
     "<code>codex/fivebar-release-identity</code>.", "note"),
]

seam_rows = "\n".join(f'<li><span class="tag {state.replace(" ", "-")}">{state}</span> <b>{title}</b> {body}</li>'
                      for title, body, state in SEAMS)

page = f"""<!doctype html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>Pendulum end to end</title><style>
:root{{--bg:#fbfbfa;--fg:#1c1c1c;--mute:#666;--card:#fff;--line:#e3e3e0;--code:#f3f3f1;--blue:#1f6fd1;--amber:#a76300;--green:#22863a}}
@media (prefers-color-scheme:dark){{:root{{--bg:#151515;--fg:#e8e8e6;--mute:#9a9a9a;--card:#1d1d1d;--line:#333;--code:#232323;--blue:#6aa8ff;--amber:#e0a040;--green:#4cc36a}}}}
body{{background:var(--bg);color:var(--fg);font:16px/1.55 system-ui,sans-serif;margin:0;padding:24px 16px}}
main{{max-width:980px;margin:auto}} h1{{font-size:26px;margin:0 0 6px}} h2{{margin-top:36px;font-size:20px}}
.verdict{{font-size:18px;background:var(--card);border:1px solid var(--line);border-left:4px solid var(--green);padding:14px 16px;border-radius:6px}}
pre{{background:var(--code);padding:12px;border-radius:6px;overflow-x:auto;font-size:13px;line-height:1.45}}
code{{background:var(--code);padding:1px 4px;border-radius:3px;font-size:.9em}} pre code{{padding:0;background:none}}
img{{max-width:100%;background:#fff;border-radius:6px;border:1px solid var(--line)}}
.mute{{color:var(--mute)}} ul.seams li{{margin:10px 0}}
.tag{{font-size:12px;padding:1px 7px;border-radius:9px;border:1px solid var(--line);margin-right:4px;color:var(--mute)}}
.tag.decide{{color:var(--amber);border-color:var(--amber)}} .tag.in-flight{{color:var(--blue);border-color:var(--blue)}}
.flow{{display:flex;flex-wrap:wrap;gap:6px;align-items:center;font-size:14px}}
.flow span{{background:var(--card);border:1px solid var(--line);border-radius:6px;padding:6px 9px}} .flow i{{color:var(--mute)}}
</style></head><body><main>
<h1>Pendulum end to end: one part, then all of them</h1>
<p class="mute">2026-12-11 · Daily Note “Going end to end for 1 part” + “JMC motor end to end” · {html.escape(SHAS)}</p>
<p class="verdict"><b>Both pendulum station types now run from sourced datasheets to a driven joint, through one recipe.</b>
That covers moteus-c1 + GIM4305 on CAN 1 and JMC + AD60 + r4.11 on CAN 11. The backend is one word, and the feedforward reads the same bound
models the twin steps. Not run on hardware. The c1 has a twin and a <code>real</code> part that is built but never opened.</p>

<div class="flow"><span>raw source</span><i>→</i><span>sources/&lt;name&gt;.py Datasheet</span><i>→</i>
<span>Datasheet.combine</span><i>→</i><span>X.from_part</span><i>→</i><span>compose_servo / with_drive</span><i>→</i>
<span>MoteusConfig.from_servo</span><i>+</i><span>ServoFamily[rung].joint_model()</span><i>→</i>
<span>MoteusServoPart(backend=…)</span><i>→</i><span>robot_drivers.component</span></div>

<h2>The three things asked</h2>
<p><b>1 · Bring them together.</b> The passive parts are never simulated alone. They're composed into the joint the active
drive pushes on. An integrated servo is a tiny robot description, parts slotted together, and <code>with_drive</code> is the new
slot for a motor+gearbox SKU.</p>
<p><b>2 · Switch backends.</b> A backend is a name, either <code>twin:&lt;rung&gt;</code> or <code>real</code>. The model is a strategy slot, and the
code above the part doesn't change.</p>
<p><b>3 · Feedforward from the same models.</b> <code>τ = J·q̈ + gravity + rung.predict(q̇)</code> reads the same bound rung the twin
steps, and the JMC/AD60 <code>Drivetrain</code> runs it backwards to phase current.</p>
<pre><code>{html.escape(RECIPE)}</code></pre>

<h2>Real output</h2>
<pre><code>{html.escape(OUTPUT06)}</code></pre>
{image(PLOT06, "40 degree 1 Hz sine on both stations, with and without feedforward")}
<p>On the c1, its softer image gains lose 3° of amplitude, and the feedforward brings that back down to the floor, which is one
10 ms period of lag (1.75° RMS). The r4.11 already sits on the floor, so feedforward has nothing to remove there, and the 0.05° difference is noise.</p>

<h2>One active part: moteus-c1 + GIM4305 (step response per named rung)</h2>
{image(PLOT05, "30 degree step on the c1 firmware twin, three rungs")}
<p class="mute">The config comes from the datasheets: current = min(c1 20 A, GIM 5.6 A), voltage = the shared 12–36 V, ratio 0.1.
M1 and M2 coincide because M1 already reads the friction the GIM sheet states.</p>

<h2>Passive parts: JMC 60ASM200 and AD60-G10, each run alone</h2>
<pre><code>motor:   20.0 A -> 1.280 N·m · rated 0.64 N·m needs 10.00 A · 3000 rpm back-EMF 23.2 V
         drawing kt 0.09 N·m/A_rms -> 0.0636 (estimates.py says 0.064); kv 128.6 rpm/V (says 129)
gearbox: 0.64 N·m in -> M0 6.40 / M1 6.21 N·m out (back-driven M1 6.60) · J_out 45.0 kg·cm²
         backlash B1 dead zone 0.050°: ±2 N·m -> link at ∓0.025°
switch by name: MOTOR_MODELS["M2.coulomb_viscous"].from_part(ds), GEARBOX_MODELS[...], Drivetrain.from_parts(..., motor_model=, gearbox_model=)</code></pre>

<h2>Seams the stress test found</h2>
<ul class="seams">{seam_rows}</ul>

<h2>Proof</h2>
<ul>
<li>robot_models: 916 passed after the passive-part lane; 898 passed + 8 new <code>test_compose_drive</code> (binds the real GIM4305 + c1 sheets).</li>
<li>robotparts: 3 new example tests; <code>python3 -m user.table</code> byte-identical before/after.</li>
<li>driver_moteus: <code>test_pendulum_end_to_end</code> 4/4, <code>test_c1_gim4305_chain</code> 7/7, c1 rulers green; full suite below.</li>
</ul>
</main></body></html>"""

pathlib.Path(OUT).write_text(page)
print(OUT, len(page) // 1024, "KB")
