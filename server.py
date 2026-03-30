"""
V2X City Grid Simulation — State-Driven Decision Engine
========================================================
Left-hand traffic · 5-State Machine · Message Pipeline · Negotiation/Cooldown
Anti-deadlock · Lane-aware · Hospital routing · Indian traffic rules

STATES:
  NORMAL       → default driving, following waypoints
  NEGOTIATING  → sent a REQUEST, waiting for responses (fixed window)
  WAITING      → cooldown after failed negotiation (no resends)
  YIELDING     → giving way to ambulance or granted request
  EMERGENCY    → reacting to EBRAKE / HAZARD (highest priority override)

MESSAGE PIPELINE (every tick):
  1. Receive messages (proximity-filtered inbox)
  2. Sort by priority (EBRAKE > HAZARD > PRIORITY > REQUEST > INTENT)
  3. Process ONLY the highest-priority class
  4. Decide ONE action
  5. Execute movement
  6. Broadcast updated state
"""

import asyncio, websockets, json, math, random, time
from enum import IntEnum

# ═══════════════════════════════════════════════════════════════
# CONSTANTS
# ═══════════════════════════════════════════════════════════════
GRID       = 60
LANE_OFFS  = [1.8, 5.2]
COMMS_R    = 60.0
FOLLOW_D   = 14.0
SAFE_GAP   = 6.0
COL_CD     = 5.0
TL_CYCLE   = 8.0
TICK_HZ    = 100
BCAST_HZ   = 30
DESPAWN    = 200.0
MAX_VEH    = 30
HOSPITAL   = (60, 60)

# Negotiation / cooldown timers
NEGOTIATE_WINDOW = 1.0   # seconds to wait for responses
WAIT_COOLDOWN    = 2.0   # seconds of cooldown after failed negotiation
STATE_TIMEOUT    = 4.0   # max seconds in any non-NORMAL state before forced reset

# ═══════════════════════════════════════════════════════════════
# GRID
# ═══════════════════════════════════════════════════════════════
INTS = {(ix*GRID, iy*GRID) for ix in (-1,0,1) for iy in (-1,0,1)}
EDGES = []
for (x,y) in INTS:
    for dx,dy,h in [(GRID,0,180),(-GRID,0,0),(0,GRID,270),(0,-GRID,90)]:
        if (x+dx, y+dy) not in INTS:
            EDGES.append(((x+dx*1.8, y+dy*1.8), h, (x,y)))

def nbrs(p):
    return [n for n in [(p[0]+d,p[1]+e) for d,e in [(GRID,0),(-GRID,0),(0,GRID),(0,-GRID)]] if n in INTS]

def make_route(target=None):
    sp, hdg, first = random.choice(EDGES)
    path = [first]; cur = first
    if target:
        for _ in range(8):
            ns = [n for n in nbrs(cur) if n not in path[-2:]]
            if not ns: break
            ns.sort(key=lambda n: math.hypot(n[0]-target[0], n[1]-target[1]))
            cur = ns[0]; path.append(cur)
            if cur == target: break
    else:
        for _ in range(random.randint(2,5)):
            ns = [n for n in nbrs(cur) if n not in path[-2:]]
            if not ns: break
            cur = random.choice(ns); path.append(cur)
    if len(path)>=2:
        dx=path[-1][0]-path[-2][0]; dy=path[-1][1]-path[-2][1]
        path.append((path[-1][0]+dx*1.8, path[-1][1]+dy*1.8))
    return sp[0], sp[1], hdg, path

# ═══════════════════════════════════════════════════════════════
# MESSAGES
# ═══════════════════════════════════════════════════════════════
class MT(IntEnum):
    EBRAKE   = 1
    HAZARD   = 2
    PRIORITY = 3
    REQUEST  = 4
    INTENT   = 5

class Msg:
    __slots__ = ('t','sid','ox','oy','sh','sx','sy','data')
    def __init__(s, t, sid, ox, oy, sh=0, sx=0, sy=0, data=None):
        s.t=t; s.sid=sid; s.ox=ox; s.oy=oy
        s.sh=sh; s.sx=sx; s.sy=sy; s.data=data or {}

# ═══════════════════════════════════════════════════════════════
# VEHICLE STATES
# ═══════════════════════════════════════════════════════════════
ST_NORMAL      = "normal"
ST_NEGOTIATING = "negotiating"
ST_WAITING     = "waiting"
ST_YIELDING    = "yielding"
ST_EMERGENCY   = "emergency"
ST_COLLIDED    = "collided"

# Colours for frontend
STATE_COL = {
    ST_NORMAL:      "#00ff88",
    ST_NEGOTIATING: "#66ccff",
    ST_WAITING:     "#aaaaaa",
    ST_YIELDING:    "#ff9900",
    ST_EMERGENCY:   "#ff3300",
    ST_COLLIDED:    "#000000",
}
AMB_COL = "#0099ff"
HAZ_COL = "#ff0000"
STOP_COL = "#aa55ff"

# ═══════════════════════════════════════════════════════════════
# TRAFFIC LIGHT
# ═══════════════════════════════════════════════════════════════
class TL:
    def __init__(s): s.axis="x"; s.t=0.0
    def tick(s,dt):
        s.t += dt
        if s.t >= TL_CYCLE: s.t=0.0; s.axis="y" if s.axis=="x" else "x"
    def ser(s): return {"green_axis":s.axis,"timer":round(s.t,1),"cycle":TL_CYCLE}

# ═══════════════════════════════════════════════════════════════
# VEHICLE AGENT
# ═══════════════════════════════════════════════════════════════
class V:
    _n = 0

    def __init__(s, x, y, hd, route, v2x=True, amb=False, rlv=False, lane=None):
        V._n += 1; s.id = V._n
        s.x = float(x); s.y = float(y)
        s.start_x = s.x; s.start_y = s.y
        s.h = math.radians(hd)
        s.spd = random.uniform(8,12) if not amb else 18.0
        s.mxs = 14.0 if not amb else 22.0
        s.v2x = v2x; s.amb = amb; s.rlv = rlv; s.acc = False; s.alive = True
        s.state = ST_NORMAL; s.state_timer = 0.0; s.cooldown_timer = 0.0
        s.inbox = []; s.action_this_tick = None; s.slow = False; s.sred = False; s.brk = False
        # Both LANE_OFFS values produce LEFT-side lanes (LHT) due to the
        # dx = x - sin(h)*loff / dy = y + cos(h)*loff formula.
        # Random choice gives two same-direction lanes per road.
        s.loff = lane if lane is not None else (1.8 if amb else random.choice(LANE_OFFS))
        s.wps = [tuple(p) for p in route]; s.wi = 0
        s.opacity = 1.0 if not rlv else 1.0 # default to visible

    # ── Coordinate helpers (Indian LHT) ──
    @property
    def ax(s): return "x" if abs(math.cos(s.h)) > abs(math.sin(s.h)) else "y"
    @property
    def dx(s): return s.x - math.sin(s.h) * s.loff
    @property
    def dy(s): return s.y + math.cos(s.h) * s.loff

    def _sender_axis(s, sh):
        return "x" if abs(math.cos(sh)) > abs(math.sin(sh)) else "y"

    def _same_road(s, sx, sy, sh):
        sax = s._sender_axis(sh)
        if sax != s.ax: return False
        if s.ax == "x": return abs(s.y - sy) < 15
        return abs(s.x - sx) < 15

    def _near_intersection(s):
        for ix,iy in INTS:
            if math.hypot(s.x-ix, s.y-iy) < 25: return True
        return False

    # ── colour for frontend ──
    @property
    def colour(s):
        if s.state == ST_COLLIDED: return STATE_COL[ST_COLLIDED]
        if s.amb: return AMB_COL
        if s.acc: return HAZ_COL
        if s.rlv: return "#ffffff" # Flashy white for Red Light Violator
        if s.sred: return STOP_COL
        return STATE_COL.get(s.state, "#00ff88")

    # ══════════════════════════════════════════════════════════
    # STEP 1-3: RECEIVE, SORT, and PROCESS messages
    # ══════════════════════════════════════════════════════════
    def process_pipeline(s):
        """
        The formal message processing pipeline.
        1. Sort inbox by priority.
        2. Process ONLY the highest-priority class.
        3. Set ONE action for this tick.
        """
        if not s.v2x or not s.inbox:
            return

        # Sort: lowest enum value = highest priority
        s.inbox.sort(key=lambda m: m.t)
        top_priority = s.inbox[0].t

        # Process only messages of the highest priority class
        for m in s.inbox:
            if m.t > top_priority:
                break  # ignore lower priority messages

            # ── EMERGENCY OVERRIDE (Rules 4, 9, 10) ──
            if m.t == MT.EBRAKE:
                s._transition(ST_EMERGENCY)
                s.brk = True
                s.action_this_tick = "HARD_STOP"
                break  # single action constraint

            elif m.t == MT.HAZARD:
                dist = math.hypot(s.x-m.sx, s.y-m.sy)
                if dist < 60:
                    haz_wps = [tuple(p) for p in m.data.get("wps", [])]
                    
                    # 1. Are we ALREADY trapped on the exact same road segment going the same way?
                    is_same_road = s._same_road(m.sx, m.sy, m.sh)
                    if is_same_road:
                        if s.ax == "x": ahead = (m.sx - s.x) * math.cos(m.sh) > 0 # Hazard is ahead of us
                        else: ahead = (m.sy - s.y) * math.sin(m.sh) > 0
                        if ahead and dist < 25:
                            s._transition(ST_EMERGENCY)
                            s.brk = True
                            s.action_this_tick = "HAZARD_BRAKE"
                            break
                            
                    # 2. V2X Smart Reroute to avoid the hazard's segment globally!
                    conflict_idx = -1
                    for i in range(s.wi, len(s.wps)):
                        if s.wps[i] in haz_wps:
                            conflict_idx = i; break
                            
                    if conflict_idx != -1:
                        conflict_wp = s.wps[conflict_idx]
                        if conflict_wp in INTS:
                            s._transition(ST_NEGOTIATING)
                            s.action_this_tick = "REROUTE_HAZARD"
                            available = nbrs(conflict_wp)
                            prev = s.wps[conflict_idx-1] if conflict_idx > 0 else (s.x, s.y)
                            
                            # Valid escape routes cannot include the node the hazard is pointing to
                            haz_next = haz_wps[-1] if haz_wps else None
                            valid = [n for n in available if n != prev and n != haz_next]
                            if valid:
                                s.wps = s.wps[:conflict_idx+1] + [random.choice(valid)]
                break

            elif m.t == MT.PRIORITY:
                # Ambulance priority processing
                amb_wps = [tuple(p) for p in m.data.get("wps", [])]
                is_same_road = False
                maxis = "x" if abs(math.cos(m.sh))>abs(math.sin(m.sh)) else "y"
                if s.ax == maxis:
                    if maxis == "x" and abs(s.y - m.sy) < 20: is_same_road = True
                    elif maxis == "y" and abs(s.x - m.sx) < 20: is_same_road = True
                    
                    # Are we in front of it?
                    dx = s.dx - m.ox; dy = s.dy - m.oy
                    fwd = dx*math.cos(m.sh) + dy*math.sin(m.sh)
                    lat = abs(-dx*math.sin(m.sh) + dy*math.cos(m.sh))
                    
                    if fwd > 0 and lat < 2.5:
                        # We are directly in its lane! We must clear it!
                        s.spd = min(s.mxs, s.spd + 10) # Speed up to clear!
                        s.sred = False # Ignore red lights to clear path!
                
                # 1. Same Road: Pull over if ambulance is behind
                if is_same_road:
                    if s.ax == "x": ahead = (s.x - m.sx) * math.cos(m.sh) > 0
                    else: ahead = (s.y - m.sy) * math.sin(m.sh) > 0
                    if ahead:
                        s._transition(ST_YIELDING)
                        s.action_this_tick = "YIELD_AMBULANCE"
                        s.loff = min(5.2, s.loff + 0.2)
                
                # 2. Intersection: Yield if ambulance's next turn is our next turn
                amb_next = amb_wps[0] if amb_wps else None
                if not is_same_road and amb_next and s.wi < len(s.wps) and s.wps[s.wi] == amb_next:
                    dd = math.hypot(s.x - amb_next[0], s.y - amb_next[1])
                    if dd < 50: # Entering range of ambulance intersection
                        s._transition(ST_YIELDING)
                        s.action_this_tick = "YIELD_AMBULANCE"
                        s.brk = True
                            
                # 3. Path Conflict: If we intersect ambulance route, deviate
                conflict_idx = -1
                for i in range(s.wi, len(s.wps)):
                    if s.wps[i] in amb_wps:
                        conflict_idx = i; break
                        
                if conflict_idx != -1:
                    conflict_wp = s.wps[conflict_idx]
                    if conflict_wp in INTS:
                        s._transition(ST_YIELDING)
                        s.action_this_tick = "REROUTE"
                        available = nbrs(conflict_wp)
                        prev = s.wps[conflict_idx-1] if conflict_idx > 0 else (s.x, s.y)
                        valid = [n for n in available if n not in amb_wps and n != prev]
                        if valid:
                            s.wps = s.wps[:conflict_idx+1] + [random.choice(valid)]
                break

            elif m.t == MT.REQUEST:
                # Simple cooperative response — auto-grant unless unsafe
                pass

            elif m.t == MT.INTENT:
                pass  # awareness only

        s.inbox.clear()

    # ══════════════════════════════════════════════════════════
    # STATE TRANSITIONS
    # ══════════════════════════════════════════════════════════
    def _transition(s, new_state):
        """Explicit state transition. Resets the state timer."""
        if s.state != new_state:
            s.state = new_state
            s.state_timer = 0.0
            if new_state == ST_WAITING:
                s.cooldown_timer = WAIT_COOLDOWN

    # ══════════════════════════════════════════════════════════
    # STEP 4-6: DECIDE, EXECUTE, BROADCAST
    # ══════════════════════════════════════════════════════════
    def update(s, dt, gax):
        """Main per-tick update: decide → execute → prepare broadcast."""
        s.action_this_tick = None
        if s.acc or s.state == ST_COLLIDED:
            s.spd = 0; return

        # ── Fade in/out ──
        if s.opacity < 1.0: s.opacity = min(1.0, s.opacity + dt*2.5)
        dfc = math.hypot(s.x, s.y)
        if dfc > DESPAWN-30: s.opacity = max(0.05, (DESPAWN-dfc)/30.0)

        # ── State timer (Rule 11: prevent stuck states) ──
        s.state_timer += dt

        # ── Cooldown countdown for WAITING state ──
        if s.state == ST_WAITING:
            s.cooldown_timer -= dt
            if s.cooldown_timer <= 0:
                s._transition(ST_NORMAL)

        # ── Parameterized Train Track Navigation ──
        if s.wi >= len(s.wps):
            s.alive = False; return
            
        A = s.wps[s.wi-1] if s.wi > 0 else (s.start_x, s.start_y)
        B = s.wps[s.wi]
        C = s.wps[s.wi+1] if s.wi+1 < len(s.wps) else None
        
        ab_x, ab_y = B[0] - A[0], B[1] - A[1]
        ab_len = math.hypot(ab_x, ab_y)
        if ab_len < 0.001: 
            s.wi += 1; return
        ab_dx, ab_dy = ab_x/ab_len, ab_y/ab_len
        
        is_turn = False
        bc_dx = bc_dy = 0
        if C is not None:
            bc_x, bc_y = C[0] - B[0], C[1] - B[1]
            if math.hypot(bc_x, bc_y) > 0.001:
                bc_dx, bc_dy = bc_x/math.hypot(bc_x, bc_y), bc_y/math.hypot(bc_x, bc_y)
                if abs(ab_dx*bc_dx + ab_dy*bc_dy) < 0.9:
                    is_turn = True
                    
        dot_B = (B[0] - s.x)*ab_dx + (B[1] - s.y)*ab_dy
        step = s.spd * dt
        R = 10.0
        
        if is_turn and dot_B <= R:
            # Entering or inside the turning circular arc
            getattr(s, 'slow', True); s.slow = True 
            cross = ab_dx * bc_dy - ab_dy * bc_dx
            cx, cy = (B[0] - R*ab_dx) - R*ab_dy*cross, (B[1] - R*ab_dy) + R*ab_dx*cross
            
            dx, dy = s.x - cx, s.y - cy
            angle = math.atan2(dy, dx)
            new_angle = angle + (step / R) * cross
            
            s.x = cx + R * math.cos(new_angle)
            s.y = cy + R * math.sin(new_angle)
            s.h = new_angle + (math.pi/2 * cross)
            
            dot_C = (s.x - B[0])*bc_dx + (s.y - B[1])*bc_dy
            if dot_C >= R: # Passed the exit point
                rem = dot_C - R
                s.wi += 1
                s.x = B[0] + (R + rem) * bc_dx
                s.y = B[1] + (R + rem) * bc_dy
                s.h = math.atan2(bc_dy, bc_dx)
        else:
            # Straight parameterization
            rx, ry = s.x - A[0], s.y - A[1]
            proj = rx*ab_dx + ry*ab_dy + step
            s.x = A[0] + ab_dx * proj
            s.y = A[1] + ab_dy * proj
            s.h = math.atan2(ab_dy, ab_dx)
            
            if (B[0] - s.x)*ab_dx + (B[1] - s.y)*ab_dy <= 0 and not is_turn:
                s.wi += 1

        # ── Traffic light (Rule 10: red light handling) ──
        if not s.rlv and not s.amb and gax != s.ax:
            for ix,iy in INTS:
                dd = math.hypot(s.x-ix, s.y-iy)
                if 12 < dd < 25:
                    dot = (ix-s.x)*math.cos(s.h) + (iy-s.y)*math.sin(s.h)
                    if dot > 0:
                        s.brk = True; s.sred = True
                        if dd < 14: s.spd = 0
                        break

        # ── Speed control (single action: braking or accelerating) ──
        if s.brk or getattr(s, 'acc', False):
            s.spd = max(0, s.spd - 30*dt)
        elif getattr(s, 'slow', False):
            s.spd = max(2.5, s.spd - 8*dt)
            s.slow = False 
        elif not s.sred:
            s.spd = min(s.mxs, s.spd + 8*dt)

        # (Position was natively updated by Parametric Train Track module)

        # ── Auto-recover from EMERGENCY/YIELDING when threat passes ──
        if s.state in (ST_EMERGENCY, ST_YIELDING, ST_NEGOTIATING) and not s.brk and not s.sred:
            if s.state_timer > 1.5:
                s._transition(ST_NORMAL)

        # ── If NORMAL and no issues, ensure driving ──
        if s.state == ST_NORMAL and not s.brk and not s.sred:
            pass  # cruising normally

        # Reset per-tick flags
        s.brk = False
        s.action_this_tick = None
    # ══════════════════════════════════════════════════════════
    # STEP 7: BROADCAST
    # ══════════════════════════════════════════════════════════
    def broadcast(s):
        if not s.v2x: return None
        if s.amb:
            return Msg(MT.PRIORITY, s.id, s.dx, s.dy, s.h, s.x, s.y, data={"wps": s.wps[s.wi:]})
        if s.acc:
            return Msg(MT.HAZARD, s.id, s.dx, s.dy, s.h, s.x, s.y, data={"wps": s.wps})
        if s.rlv:
            for ix,iy in INTS:
                if math.hypot(s.x-ix, s.y-iy) < 8:
                    return Msg(MT.HAZARD, s.id, s.dx, s.dy, s.h, s.x, s.y, data={"wps": s.wps})
        return Msg(MT.INTENT, s.id, s.dx, s.dy, s.h, s.x, s.y,
                   data={"speed": round(s.spd,1), "state": s.state})

    def ser(s):
        return {
            "id": s.id, "x": round(s.dx,1), "y": round(s.dy,1),
            "heading": round(math.degrees(s.h),1), "speed": round(s.spd,1),
            "color": s.colour, "state": s.state,
            "is_v2x": s.v2x, "is_amb": s.amb, "accident": s.acc,
            "opacity": round(s.opacity, 2),
        }

# ═══════════════════════════════════════════════════════════════
# SIMULATION
# ═══════════════════════════════════════════════════════════════
class Sim:
    def __init__(s):
        s.vs = []; s.tl = TL(); s.paused = False; s.show_c = True
        s.cpairs = {}
        s.stats = {"collisions_prevented":0, "yields":0, "active_alerts":0, "total_vehicles":0}

    def spawn(s, dt):
        if len(s.vs) >= MAX_VEH: return
        if random.random() < 0.012 * dt * TICK_HZ:
            sx,sy,hd,rt = make_route()
            if all(math.hypot(v.dx-sx, v.dy-sy) > 12 for v in s.vs):
                s.vs.append(V(sx, sy, hd, rt, v2x=True))

    def v2x_safety_system(s, dt):
        """Foolproof Cooperative Avoidance & Physical Collision Detection"""
        
        # 1. HARD DETECT COLLISIONS
        for i in range(len(s.vs)):
            for j in range(i+1, len(s.vs)):
                a = s.vs[i]; b = s.vs[j]
                if a.state == ST_COLLIDED and b.state == ST_COLLIDED: continue
                # Use actual rendered positions dx,dy
                if math.hypot(a.dx - b.dx, a.dy - b.dy) < 3.2:
                    if not a.amb and not b.amb:
                        a.state = ST_COLLIDED; a.spd = 0; a.acc = True; a.brk = True
                        b.state = ST_COLLIDED; b.spd = 0; b.acc = True; b.brk = True

        # 2. OMNIDIRECTIONAL PROXIMITY SENSOR (Ultimate Bumper Guard)
        for a in s.vs:
            if a.state == ST_COLLIDED or getattr(a, 'acc', False): continue
            for b in s.vs:
                if a.id == b.id: continue
                
                dx_ab = b.dx - a.dx
                dy_ab = b.dy - a.dy
                dist = math.hypot(dx_ab, dy_ab)
                
                if dist < 17.0:
                    h_dot = math.cos(a.h)*math.cos(b.h) + math.sin(a.h)*math.sin(b.h)
                    fwd_b = dx_ab*math.cos(a.h) + dy_ab*math.sin(a.h)
                    lat_b = abs(-dx_ab*math.sin(a.h) + dy_ab*math.cos(a.h))
                    
                    if b.state == ST_COLLIDED:
                        if fwd_b > 0 and lat_b < 3.0: 
                            a.brk = True; a.spd = 0
                        continue
                        
                    # 2A. OMNIDIRECTIONAL CRITICAL BOUNDING BOX (< 4.8m)
                    # Protects against side-sweeps, T-bones, and angled merges regardless of heading
                    # Use a dynamic lateral box: tight (2.2m) for parallel cars to ignore adjacent lanes (3.4m apart),
                    # wide (3.8m) for angled cars whose 4m length sweeps sideways into our lane.
                    lat_thresh = 2.2 if h_dot > 0.8 else 3.8
                    
                    if dist < 4.8 and fwd_b > 0.5 and lat_b < lat_thresh:
                        fwd_a = (-dx_ab)*math.cos(b.h) + (-dy_ab)*math.sin(b.h)
                        lat_a = abs(dx_ab*math.sin(b.h) - dy_ab*math.cos(b.h))
                        
                        lat_thresh_a = 2.2 if h_dot > 0.8 else 3.8
                        mutual = (fwd_a > -1.0 and lat_a < lat_thresh_a)
                        
                        if mutual and h_dot > 0.8:
                            # Only use ID-based lock logic for parallel/head-on gridlock
                            if a.id > b.id:
                                a.brk = True; a.spd = 0
                        else:
                            # Cross-traffic T-bone or normal proximity prevention
                            a.brk = True; a.spd = 0
                            
                    # 2B. LONG-RANGE YIELDING SENSOR 
                    elif h_dot > 0.8: # Same direction lane following
                        if fwd_b > 0 and lat_b < 2.0:
                            if fwd_b < 5.5:
                                a.brk = True; a.spd = 0
                            elif fwd_b < 11.0:
                                getattr(a, 'slow', True); a.slow = True 
                                a.spd = min(a.spd, max(b.spd, 1.0))
                            else:
                                getattr(a, 'slow', True); a.slow = True
                        
        def gen_path(v, max_dist=45):
            if getattr(v, 'sred', False):
                return [(v.dx - math.cos(v.h)*2.0, v.dy - math.sin(v.h)*2.0), (v.dx, v.dy)] * 25
            
            # Start path 3.0m behind the vehicle to represent its physical rear bumper.
            # This prevents yielding vehicles from accelerating into the side of a passing car.
            pts = [(v.dx - math.cos(v.h)*3.0, v.dy - math.sin(v.h)*3.0), (v.dx, v.dy)]

            cx, cy = v.x, v.y
            wi = v.wi
            spd = max(10.0, v.spd)
            sim_dt = 0.2
            
            for _ in range(50):
                if wi >= len(v.wps): break
                A = v.wps[wi-1] if wi > 0 else (v.start_x, v.start_y)
                B = v.wps[wi]
                C = v.wps[wi+1] if wi+1 < len(v.wps) else None
                
                ab_x, ab_y = B[0] - A[0], B[1] - A[1]
                ab_len = math.hypot(ab_x, ab_y)
                if ab_len < 0.001: wi+=1; continue
                ab_dx, ab_dy = ab_x/ab_len, ab_y/ab_len
                
                is_turn = False
                bc_dx = bc_dy = 0
                if C is not None:
                    bc_x, bc_y = C[0] - B[0], C[1] - B[1]
                    if math.hypot(bc_x, bc_y) > 0.001:
                        bc_dx, bc_dy = bc_x/math.hypot(bc_x, bc_y), bc_y/math.hypot(bc_x, bc_y)
                        if abs(ab_dx*bc_dx + ab_dy*bc_dy) < 0.9:
                            is_turn = True
                            
                dot_B = (B[0] - cx)*ab_dx + (B[1] - cy)*ab_dy
                step = spd * sim_dt
                R = 10.0
                
                if is_turn and dot_B <= R:
                    spd = max(5.0, spd - 8*sim_dt)
                    step = spd * sim_dt
                    
                    cross = ab_dx * bc_dy - ab_dy * bc_dx
                    ccx, ccy = (B[0] - R*ab_dx) - R*ab_dy*cross, (B[1] - R*ab_dy) + R*ab_dx*cross
                    
                    dx, dy = cx - ccx, cy - ccy
                    angle = math.atan2(dy, dx)
                    new_angle = angle + (step / R) * cross
                    
                    cx = ccx + R * math.cos(new_angle)
                    cy = ccy + R * math.sin(new_angle)
                    ch = new_angle + (math.pi/2 * cross)
                    
                    dot_C = (cx - B[0])*bc_dx + (cy - B[1])*bc_dy
                    if dot_C >= R:
                        rem = dot_C - R
                        wi += 1
                        cx = B[0] + (R + rem) * bc_dx
                        cy = B[1] + (R + rem) * bc_dy
                        ch = math.atan2(bc_dy, bc_dx)
                else:
                    rx, ry = cx - A[0], cy - A[1]
                    proj = rx*ab_dx + ry*ab_dy + step
                    cx = A[0] + ab_dx * proj
                    cy = A[1] + ab_dy * proj
                    ch = math.atan2(ab_dy, ab_dx)
                    
                    if (B[0] - cx)*ab_dx + (B[1] - cy)*ab_dy <= 0 and not is_turn:
                        wi += 1
                        
                pts.append((cx - math.sin(ch)*v.loff, cy + math.cos(ch)*v.loff))
            return pts

        # 2.5 SPILLBACK PREVENTION ("Don't Block the Box")
        for a in s.vs:
            if getattr(a, 'acc', False) or getattr(a, 'brk', False) or a.state == ST_COLLIDED: continue
            if getattr(a, 'amb', False) or a.state == ST_YIELDING: continue
            
            if a.wi < len(a.wps) - 1 and a.wps[a.wi] in INTS:
                tgt = a.wps[a.wi]
                dist_a = math.hypot(a.dx - tgt[0], a.dy - tgt[1])
                
                # Check vehicles approaching the intersection that are between 12m and 25m away limit
                if 12 < dist_a < 25:
                    next_tgt = a.wps[a.wi+1]
                    ex_dx = next_tgt[0] - tgt[0]; ex_dy = next_tgt[1] - tgt[1]
                    L = math.hypot(ex_dx, ex_dy)
                    if L > 0.1:
                        ex_dx /= L; ex_dy /= L
                        
                        blocked = False
                        for b in s.vs:
                            if a.id == b.id or b.spd > 2.0: continue
                            
                            b_dot = math.cos(b.h)*ex_dx + math.sin(b.h)*ex_dy
                            if b_dot > 0.5: # B is travelling out the same exit direction
                                bx = b.dx - tgt[0]; by = b.dy - tgt[1]
                                fwd = bx * ex_dx + by * ex_dy
                                lat = abs(-bx * ex_dy + by * ex_dx)
                                
                                # if B is parked on the exit branch within 30m of the intersection center
                                if 0 < fwd < 30 and lat < 8.0:
                                    blocked = True
                                    break
                                    
                        if blocked:
                            a.brk = True
                            a.state = ST_WAITING # Use waiting state for visual indicator instead of sred purple
                            stop_dist = max(0.1, dist_a - 12.0)
                            req_brk = (a.spd**2) / (2 * stop_dist)
                            a.spd = max(0, a.spd - max(15, req_brk)*dt)
                            if dist_a < 13.0: a.spd = 0
                            
        # 3. V2X INTERSECTION TURN-MANAGER
        for a in s.vs:
            if not a.v2x or a.state == ST_COLLIDED or getattr(a, 'acc', False) or getattr(a, 'brk', False): continue
            
            if a.wi >= len(a.wps): continue
            tgt = a.wps[a.wi]
            if tgt not in INTS: continue
            
            dist_a = math.hypot(a.dx - tgt[0], a.dy - tgt[1])
            if dist_a > 35: continue
            
            path_a = gen_path(a)
            yields_to = None
            
            for b in s.vs:
                if not b.v2x or a.id == b.id or b.state == ST_COLLIDED or getattr(b, 'acc', False): continue
                if getattr(b, 'sred', False): continue # Do not yield to vehicles that are halted by a red light
                
                is_b_approaching = False
                b_leaving = False
                
                if b.wi < len(b.wps) and b.wps[b.wi] == tgt:
                    is_b_approaching = True
                elif b.wi > 0 and b.wps[b.wi-1] == tgt:
                    b_leaving = True
                    
                if not is_b_approaching and not b_leaving: continue
                
                # Ambulances supersede all
                if b.amb and not a.amb:
                    yields_to = b; break
                if a.amb and not b.amb: continue
                
                dist_b = math.hypot(b.dx - tgt[0], b.dy - tgt[1])
                
                if a.wi > 0 and a.wps[a.wi-1] == tgt:
                    continue # A is leaving, A doesn't yield 
                
                priority_b = False
                if b_leaving:
                    if dist_b > 15: continue # B has fully cleared the intersection footprint
                    priority_b = True
                else: # both approaching
                    if dist_b < dist_a - 1.0: priority_b = True
                    elif dist_a < dist_b - 1.0: priority_b = False
                    else: priority_b = b.id < a.id 
                
                if priority_b:
                    path_b = gen_path(b)
                    conflict = False
                    for pa in path_a:
                        if abs(pa[0]-tgt[0]) > 14 or abs(pa[1]-tgt[1]) > 14: continue
                        for pb in path_b:
                            if abs(pb[0]-tgt[0]) > 14 or abs(pb[1]-tgt[1]) > 14: continue
                            if math.hypot(pa[0]-pb[0], pa[1]-pb[1]) < 3.2:
                                conflict = True; break
                        if conflict: break
                        
                    if conflict:
                        yields_to = b
                        break

            if yields_to:
                if dist_a < 15:
                    a.brk = True
                    a.spd = max(0, a.spd - 50*dt)
                    if a.spd < 0.5: a.spd = 0
                else:
                    getattr(a, 'slow', True); a.slow = True 
                
                if a.state == ST_NORMAL: a.state = ST_NEGOTIATING
                s.stats["collisions_prevented"] += 1


    def message_bus(s, now):
        """Mesh Network Protocol: Multi-hop flooding for critical messages."""
        msgs = []
        for v in s.vs:
            m = v.broadcast()
            if m: msgs.append(m)

        ac = 0; yc = 0
        hopped = set()
        current_wave = msgs
        
        for _hop in range(4): # 4 hops for city-wide mesh propagation
            next_wave = []
            for m in current_wave:
                for v in s.vs:
                    if v.id == m.sid or not v.v2x: continue
                    sig = (m.t, m.sid, v.id)
                    if sig in hopped: continue
                    if math.hypot(v.dx-m.ox, v.dy-m.oy) <= COMMS_R:
                        hopped.add(sig)
                        v.inbox.append(m)
                        if m.t <= MT.HAZARD: ac += 1
                        if m.t == MT.PRIORITY: yc += 1
                        
                        if m.t in (MT.PRIORITY, MT.HAZARD):
                            next_wave.append(Msg(m.t, m.sid, v.dx, v.dy, m.sh, m.sx, m.sy, m.data))
            current_wave = next_wave
            if not current_wave: break

        s.stats["active_alerts"] = ac
        s.stats["yields"] += yc

    def tick(s, dt, now):
        if s.paused: return

        s.tl.tick(dt)
        s.spawn(dt)

        # Pipeline: 1-3. Distribute messages → vehicles process pipeline
        s.message_bus(now)
        for v in s.vs:
            v.process_pipeline()

        # Reset per-tick cumulative states BEFORE safety checks
        for v in s.vs:
            v.sred = False

        # Pipeline: Safety override and Intersection Logic
        s.v2x_safety_system(dt)

        # Pipeline: 4-6. Each vehicle decides, executes, broadcasts
        gax = s.tl.axis
        for v in s.vs:
            v.update(dt, gax)

        # Cull despawned
        s.vs = [v for v in s.vs if v.alive and math.hypot(v.x,v.y) < DESPAWN]
        s.stats["total_vehicles"] = len(s.vs)

    def cmd(s, c):
        if c in ("SPAWN_AMBULANCE", "amb"):
            if sum(1 for v in s.vs if v.amb) == 0:
                sx, sy, hd, rt = make_route(target=HOSPITAL)
                v = V(sx, sy, hd, rt, v2x=True, amb=True)
                s.vs.append(v)
        elif c == "TRIGGER_RLV":
            ax = s.tl.axis; ix, iy = 0, 0
            if ax == "x": # y is red
                sx, sy = ix + LANE_OFFS[0], iy + 70; hd = 270; target = (ix, -GRID)
            else: # x is red
                sx, sy = ix + 70, iy - LANE_OFFS[0]; hd = 180; target = (-GRID, iy)
            rt = [(ix, iy), target]
            v = V(sx, sy, hd, rt, v2x=True, rlv=True); v.spd=20; s.vs.append(v)
        elif c == "TRIGGER_ACCIDENT":
            cs = [v for v in s.vs if not v.amb and not v.acc and v.spd>2]
            if cs: 
                v = random.choice(cs)
                v.acc = True; v.state = ST_COLLIDED; v.spd = 0; v.brk = True
        elif c == "SPAWN_CAR":
            sx,sy,hd,rt = make_route()
            s.vs.append(V(sx,sy,hd,rt, v2x=True))
        elif c == "TOGGLE_COMMS": s.show_c = not s.show_c
        elif c == "PAUSE": s.paused = not s.paused
        elif c == "RESET":
            s.vs.clear(); s.cpairs.clear()
            s.stats = {"collisions_prevented":0,"yields":0,"active_alerts":0,"total_vehicles":0}

    def frame(s):
        return {
            "vehicles": [v.ser() for v in s.vs],
            "traffic_light": s.tl.ser(),
            "show_comms": s.show_c,
            "stats": s.stats,
            "hospital": list(HOSPITAL),
        }

# ═══════════════════════════════════════════════════════════════
# WEBSOCKET SERVER
# ═══════════════════════════════════════════════════════════════
async def run(ws):
    print("✓ Frontend connected — state-driven engine active")
    sim = Sim(); last = time.time(); lb = last
    try:
        while True:
            now = time.time(); dt = min(now-last, 0.05); last = now
            try:
                raw = await asyncio.wait_for(ws.recv(), timeout=0.0001)
                d = json.loads(raw)
                if "command" in d: sim.cmd(d["command"])
            except: pass
            sim.tick(dt, now)
            if now - lb >= 1/BCAST_HZ:
                await ws.send(json.dumps(sim.frame())); lb = now
            await asyncio.sleep(1/TICK_HZ)
    except websockets.exceptions.ConnectionClosed:
        print("✗ Disconnected")

async def main():
    print("="*56)
    print("  V2X State-Driven Simulation — ws://localhost:8765")
    print("  States: NORMAL | NEGOTIATING | WAITING | YIELDING | EMERGENCY")
    print("="*56)
    async with websockets.serve(run, "localhost", 8765):
        await asyncio.Future()

if __name__ == "__main__":
    asyncio.run(main())
