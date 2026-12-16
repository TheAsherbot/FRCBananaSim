#!/usr/bin/env python3
"""Relative frame-cost model for BananaSim venue presets.

Grounded in code (e9a803e):
- ShaderLibrary PBR frag: Low = 1 Lambert key, early return, no light loop.
  Medium/High/Ultra = GGX loop over uLightCount (early-out on range/cone/NdotL),
  ~90 ALU/effective light. High/Ultra add IBL (irradiance+prefilter+BRDF = 3 taps).
  Ultra adds clearcoat GGX per light + wear (EvaluateScratchSignal = 3x
  ValueNoise3D + 1 more = 4 noise evals, each 8 corner hashes).
- CSM shadow sampled ONCE per fragment (keyShadow); spot shadow sampled
  PER LIGHT. Filter taps: Hard 1, PCF3 9, PCF5 25, Poisson 8, PCSS ~14, VSM 1.
- Shadow geometry: opaque GLB combined mesh redrawn per pass
  (CSM = cascadeCount passes, spot = spotCount passes into atlas,
   point = 6 faces/light). Depth-only, 1 draw/GLB.
- Low/Diagnostic: direct to default FBO. Medium+: RGBA16F HDR FBO + skybox
  fullscreen + post composite fullscreen + depth blit.
  Bloom = extract + 4 blur passes at half res, 9 taps each.
- Triangles: field decimated ~266k, robot+balls+primitives ~200k est.
  Main window 1600x900 = 1.44 Mpx, overdraw ~1.3x.
Calibration: measured 2026-12-14 frame 1.77 ms, physics 0.98, Present 0.24
(pre-Block9 legacy-ish render). Fixed physics+CPU+present held constant;
only render delta varies. Absolute ms are estimates for a mid discrete GPU;
ratios are the deliverable. Windows FPS is truth.
"""
PIX = 1600*900*1.3          # shaded fragments incl overdraw
TRI_MAIN = 466_000          # field 266k + robot/balls/prims ~200k
TRI_SHADOW = 300_000        # opaque combined GLB subset
FIXED_MS = 1.45             # physics 0.98 + CPU/update ~0.12 (present in render bw)
# GPU throughput assumptions (mid discrete, conservative effective rates)
ALU_PER_MS = 4.0e9         # ~1.2 TFLOP effective fragment ALU
TAP_PER_MS = 4.0e8         # texture taps
TRI_PER_MS = 4.0e6         # vertex+raster setup, depth-only cheaper x0.6
BW_BYTES_PER_MS = 3.0e8    # 200 GB/s effective

TAPS = {'Hard':1,'Pcf3x3':9,'Pcf5x5':25,'RotatedPoisson':8,'Pcss':14,'Vsm':1}

def frag_alu_taps(tier, eff_lights, ibl, shadow_taps_once, shadow_taps_per_light):
    if tier == 'Low':
        return 30, shadow_taps_once  # Lambert; CSM sample only if CSM on
    alu, taps = 60, 1                # base, F0, emissive; baseColor tap (mostly untextured)
    alu += eff_lights * 90           # GGX NDF+G+F per effective light
    taps += shadow_taps_once + eff_lights * shadow_taps_per_light
    if tier in ('High','Ultra') and ibl:
        alu += 40; taps += 3         # irradiance, prefilter, BRDF LUT
    if tier == 'Ultra':
        alu += eff_lights * 55       # clearcoat GGX per light
        alu += 260                   # 4x ValueNoise3D wear + carpet weave
        if ibl: taps += 2            # clearcoat prefilter+BRDF
    return alu, taps

def cost(name, tier, lights, eff_frac, shadow_mode, cascades=2, spot_lights=0,
         shadow_res=1024, filt='Hard', ibl=False, bloom=False):
    eff = lights * eff_frac
    taps_once = TAPS[filt] if shadow_mode in ('CSM','Hybrid') else 0
    taps_per = TAPS[filt] if shadow_mode in ('Spot','Hybrid') else 0
    alu, taps = frag_alu_taps(tier, eff, ibl, taps_once, taps_per)
    frag_ms = PIX * alu / ALU_PER_MS + PIX * taps / TAP_PER_MS
    vert_ms = TRI_MAIN / TRI_PER_MS
    passes = {'Off':0,'CSM':cascades,'Spot':spot_lights,
              'Hybrid':cascades+spot_lights,'Point':6*spot_lights}[shadow_mode]
    shadow_ms = passes * TRI_SHADOW / TRI_PER_MS * 0.6
    # shadow map raster fill: passes * res^2 depth texels (spot atlas total = res^2)
    fill_tex = (cascades*shadow_res**2 if shadow_mode in ('CSM','Hybrid') else 0) \
             + (shadow_res**2 if shadow_mode in ('Spot','Hybrid') else 0)
    shadow_ms += fill_tex * 4 / BW_BYTES_PER_MS
    hdr = tier not in ('Low','Diagnostic')
    post_ms = 0.0
    if hdr:
        # skybox fs + RGBA16F write/read + depth blit + composite
        post_ms = PIX*20/ALU_PER_MS + (1600*900*(8+8+4+4))/BW_BYTES_PER_MS
        if bloom:  # extract + 4x 9-tap blur at half res
            post_ms += 5 * (800*450) * 9 / TAP_PER_MS + 5*800*450*16/BW_BYTES_PER_MS
    render = frag_ms + vert_ms + shadow_ms + post_ms
    return dict(name=name, frag=frag_ms, vert=vert_ms, shadow=shadow_ms,
                post=post_ms, render=render, total=FIXED_MS+render)

rows = [
 cost('Performance/Legacy Fast (lowest)','Low',1,1.0,'Off'),
 cost('Championship Arena (existing)','High',6,0.65,'CSM',2,4,1024,'RotatedPoisson',True,True),
 cost('Broadcast Studio (existing)','Ultra',8,0.6,'Hybrid',2,2,2048,'Pcss',True,True),
 cost('Cand A High 6L CSM1024 Pois IBL bloom','High',6,0.65,'CSM',2,0,1024,'RotatedPoisson',True,True),
 cost('Cand B High 4L CSM1024 Pois IBL noBloom','High',4,0.75,'CSM',2,0,1024,'RotatedPoisson',True,False),
 cost('Cand C High 4L CSM1024 Pois IBL bloom','High',4,0.75,'CSM',2,0,1024,'RotatedPoisson',True,True),
 cost('Cand D High 6L CSM1024 Pois IBL noBloom','High',6,0.65,'CSM',2,0,1024,'RotatedPoisson',True,False),
 cost('Cand E Medium 4L CSM1024 Pois noIBL','Medium',4,0.75,'CSM',2,0,1024,'RotatedPoisson',False,False),
 cost('Cand F Ultra 4L CSM1024 Pois IBL noBloom','Ultra',4,0.75,'CSM',2,0,1024,'RotatedPoisson',True,False),
 cost('Cand G High 4L Spot4x1024 PCF3 IBL','High',4,0.75,'Spot',0,4,1024,'Pcf3x3',True,False),
 cost('Cand H High 4L CSM2048 Pois IBL','High',4,0.75,'CSM',2,0,2048,'RotatedPoisson',True,False),
 cost('Cand I High 4L CSM1024 Hard IBL','High',4,0.75,'CSM',2,0,1024,'Hard',True,False),
 cost('Realistic Performance (chosen)','High',3,0.75,'CSM',2,0,1024,'RotatedPoisson',True,False),
 cost('Cand K High 2L CSM1024 Pois IBL noBloom','High',2,0.85,'CSM',2,0,1024,'RotatedPoisson',True,False),
 cost('Cand L High 3L CSM1024 PCF3 IBL noBloom','High',3,0.8,'CSM',2,0,1024,'Pcf3x3',True,False),
 cost('Cand M Medium 4L CSM1024 Pois (hemi)','Medium',4,0.75,'CSM',2,0,1024,'RotatedPoisson',False,False),
]
base = rows[0]['total']
print(f"{'preset':44s} {'frag':>6s} {'vert':>6s} {'shad':>6s} {'post':>6s} {'render':>7s} {'total':>6s} {'xLow':>6s} {'FPS':>6s}")
for r in rows:
    print(f"{r['name']:44s} {r['frag']:6.3f} {r['vert']:6.3f} {r['shadow']:6.3f} "
          f"{r['post']:6.3f} {r['render']:7.3f} {r['total']:6.3f} {r['total']/base:6.3f} {1000/r['total']:6.0f}")
print(f"\nBudget: total <= {base*1.25:.3f} ms (1.25x lowest {base:.3f} ms)")
# sensitivity: fixed share smaller (physics lighter) -> ratios worse
for fixed in (0.7, 1.1, 1.4):
    b = fixed + rows[0]['render']
    print(f"fixed={fixed:.1f}ms: CandB x{(fixed+rows[4]['render'])/b:.3f}  CandC x{(fixed+rows[5]['render'])/b:.3f}  Champ x{(fixed+rows[1]['render'])/b:.3f}")
