import tkinter as tk
from tkinter import simpledialog, messagebox, ttk
import math
import cmath
import copy
import time
from collections import deque

# Tente importar matplotlib
try:
    import matplotlib.pyplot as plt
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
    from matplotlib.animation import FuncAnimation
    import numpy as np
    HAS_MATPLOTLIB = True
    plt.style.use('dark_background')
except ImportError:
    HAS_MATPLOTLIB = False

# --- Configurações Globais ---
GRID_SIZE = 20
COLOR_WIRE = '#374151'
COLOR_WIRE_SELECTED = '#2563eb'
COLOR_COMPONENT = '#000000'
COLOR_SELECTED = '#2563eb'
COLOR_HOVER = '#6b7280'
COLOR_PORT = '#ef4444' 
COLOR_PORT_HOVER = '#22c55e'
COLOR_WIRE_HOVER = '#f59e0b' 
COLOR_TEXT = '#1f2937'
COLOR_MEASURE = '#0284c7'

class Utils:
    @staticmethod
    def snap(val):
        return round(val / GRID_SIZE) * GRID_SIZE

    @staticmethod
    def parse_value(val_str):
        if not val_str: return 0.0
        try:
            text = str(val_str).strip().replace(',', '.')
            text = text.replace('Ω', '').replace('V', '').replace('A', '').replace('F', '').replace('H', '').strip()
            
            if not text: return 0.0
            
            suffixes = {'k': 1e3, 'K': 1e3, 'M': 1e6, 'G': 1e9, 'm': 1e-3, 'u': 1e-6, 'µ': 1e-6, 'n': 1e-9, 'p': 1e-12}
            last_char = text[-1]
            if last_char in suffixes:
                return float(text[:-1]) * suffixes[last_char]
            return float(text)
        except:
            return 0.0

    @staticmethod
    def format_eng(val, unit):
        if val == 0: return f"0 {unit}"
        abs_val = abs(val)
        if abs_val >= 1e9: return f"{val/1e9:.2f} G{unit}"
        if abs_val >= 1e6: return f"{val/1e6:.2f} M{unit}"
        if abs_val >= 1e3: return f"{val/1e3:.2f} k{unit}"
        if abs_val >= 1: return f"{val:.2f} {unit}"
        if abs_val >= 1e-3: return f"{val*1e3:.2f} m{unit}"
        if abs_val >= 1e-6: return f"{val*1e6:.2f} µ{unit}"
        if abs_val >= 1e-9: return f"{val*1e9:.2f} n{unit}"
        return f"{val:.2e} {unit}"
    
    @staticmethod
    def format_complex(c_val, unit, is_ac):
        mag = abs(c_val)
        disp_mag = mag / math.sqrt(2) if is_ac else mag
        if not is_ac:
            return Utils.format_eng(mag, unit)
        phase = math.degrees(cmath.phase(c_val))
        return f"{Utils.format_eng(disp_mag, unit)} ∠{phase:.1f}°"

    @staticmethod
    def get_manhattan_path(x1, y1, x2, y2, components=[]):
        mid_hv = (x2, y1)
        mid_vh = (x1, y2)
        
        def count_collisions_segment(p1, p2):
            collisions = 0
            sx, ex = min(p1[0], p2[0]), max(p1[0], p2[0])
            sy, ey = min(p1[1], p2[1]), max(p1[1], p2[1])
            for c in components:
                size = 15 
                cx1, cy1 = c.x - size, c.y - size
                cx2, cy2 = c.x + size, c.y + size
                if (sx < cx2 and ex > cx1 and sy < cy2 and ey > cy1):
                    collisions += 1000
            return collisions

        cost_hv = count_collisions_segment((x1, y1), mid_hv) + count_collisions_segment(mid_hv, (x2, y2))
        cost_vh = count_collisions_segment((x1, y1), mid_vh) + count_collisions_segment(mid_vh, (x2, y2))
        return [(x1, y1), mid_vh, (x2, y2)] if cost_vh < cost_hv else [(x1, y1), mid_hv, (x2, y2)]
    
    @staticmethod
    def dist_point_line_segment(px, py, x1, y1, x2, y2):
        l2 = (x1-x2)**2 + (y1-y2)**2
        if l2 == 0: return math.hypot(px-x1, py-y1)
        t = ((px-x1)*(x2-x1) + (py-y1)*(y2-y1)) / l2
        t = max(0, min(1, t))
        proj_x = x1 + t*(x2-x1)
        proj_y = y1 + t*(y2-y1)
        return math.hypot(px-proj_x, py-proj_y)

class Component:
    def __init__(self, comp_type, x, y, value, comp_id):
        self.type = comp_type
        self.x = x
        self.y = y
        self.value = value
        self.id = comp_id
        self.rotation = 90 if self.type == 'gnd' else 0
        self.is_hovered = False
        self.freq = 60.0
        self.offset = 0.0
        
        # Resultados Estáticos (Phasor)
        self.res_v = 0j
        self.res_i = 0j
        self.res_s = 0j
        self.has_result = False
        
        # Estado Transiente (Tempo Real)
        self.v_prev = 0.0 
        self.i_prev = 0.0

    def get_name(self):
        return f"{self.type.upper()} {self.id}"

    def get_ports(self):
        if self.type == 'gnd':
            dist = 20
            rad = math.radians(self.rotation)
            dx = int(dist * math.cos(rad))
            dy = int(dist * math.sin(rad))
            return [(self.x - dx, self.y - dy)]
        else:
            dist = 40
            rad = math.radians(self.rotation)
            dx = int(dist * math.cos(rad))
            dy = int(dist * math.sin(rad))
            return [(self.x - dx, self.y - dy), (self.x + dx, self.y + dy)]

    def contains_point(self, x, y):
        return abs(x - self.x) < 30 and abs(y - self.y) < 30

    def draw(self, canvas, show_values, is_selected=False):
        tag = f"comp_{self.id}"
        current_color = COLOR_SELECTED if is_selected else (COLOR_HOVER if self.is_hovered else COLOR_COMPONENT)
        width = 3 if is_selected else 2

        self.draw_leads(canvas, tag, current_color, width)
        
        if self.type == 'dc': self.draw_dc_source(canvas, tag, current_color, width)
        elif self.type == 'ac': self.draw_ac_source(canvas, tag, current_color, width)
        elif self.type == 'resistor': self.draw_resistor(canvas, tag, current_color, width)
        elif self.type == 'capacitor': self.draw_capacitor(canvas, tag, current_color, width)
        elif self.type == 'inductor': self.draw_inductor(canvas, tag, current_color, width)
        elif self.type == 'gnd': self.draw_ground(canvas, tag, current_color, width)
        elif self.type == 'voltmeter': self.draw_meter(canvas, tag, current_color, width, "V")
        elif self.type == 'ammeter': self.draw_meter(canvas, tag, current_color, width, "A")

        if self.type != 'gnd' and show_values:
            self.draw_text(canvas, tag, is_selected)

    def draw_leads(self, canvas, tag, color, width):
        gap = 18
        if self.type == 'capacitor': gap = 6
        if self.type == 'gnd': gap = 0
        ports = self.get_ports()
        
        if self.type == 'gnd':
            px, py = ports[0]
            canvas.create_line(px, py, self.x, self.y, fill=color, width=2, tags=tag)
            canvas.create_oval(px-3, py-3, px+3, py+3, fill=COLOR_PORT, outline=color, tags=tag)
        else:
            p0, p1 = ports[0], ports[1]
            rad = math.radians(self.rotation)
            gx, gy = math.cos(rad) * gap, math.sin(rad) * gap
            canvas.create_line(p0[0], p0[1], self.x - gx, self.y - gy, fill=color, width=2, tags=tag)
            canvas.create_line(p1[0], p1[1], self.x + gx, self.y + gy, fill=color, width=2, tags=tag)
            for px, py in ports:
                canvas.create_oval(px-3, py-3, px+3, py+3, fill=COLOR_PORT, outline=color, tags=tag)

    def draw_text(self, canvas, tag, is_selected):
        display_text = ""
        if self.has_result and self.type in ['voltmeter', 'ammeter']:
            if self.type == 'voltmeter':
                display_text = Utils.format_complex(self.res_v, "V", isinstance(self.res_v, complex) and self.res_v.imag != 0)
            else:
                display_text = Utils.format_complex(self.res_i, "A", isinstance(self.res_i, complex) and self.res_i.imag != 0)
            font_color = COLOR_MEASURE
            font_w = 'bold'
        else:
            if self.type == 'ac':
                v_peak = self.value
                v_pp = v_peak * 2
                v_rms = v_peak / math.sqrt(2)
                display_text = f"{v_pp:.1f} Vpp\n({v_rms:.1f} Vrms)\n{self.freq}Hz"
            else:
                display_text = self.format_value()
            font_color = COLOR_SELECTED if is_selected else COLOR_TEXT
            font_w = 'bold' if is_selected else 'normal'

        offset = 50
        if self.type in ['voltmeter', 'ammeter']:
            offset = 80 

        if self.rotation == 0: tx, ty = self.x, self.y + offset
        elif self.rotation == 90: tx, ty = self.x + offset, self.y
        elif self.rotation == 180: tx, ty = self.x, self.y - offset
        elif self.rotation == 270: tx, ty = self.x - offset, self.y
        else: tx, ty = self.x, self.y + offset
        canvas.create_text(tx, ty, text=display_text, font=('Segoe UI', 9, font_w), fill=font_color, tags=tag)

    # --- Símbolos ---
    def draw_dc_source(self, canvas, tag, color, w):
        r = 18
        canvas.create_oval(self.x-r, self.y-r, self.x+r, self.y+r, outline=color, width=w, fill='white', tags=tag)
        rad = math.radians(self.rotation)
        ux, uy = math.cos(rad), math.sin(rad)
        canvas.create_text(self.x + ux*8, self.y + uy*8, text="+", font=('Arial', 11, 'bold'), fill=color, tags=tag)
        canvas.create_text(self.x - ux*8, self.y - uy*8, text="-", font=('Arial', 13, 'bold'), fill=color, tags=tag)

    def draw_ac_source(self, canvas, tag, color, w):
        r = 18
        canvas.create_oval(self.x-r, self.y-r, self.x+r, self.y+r, outline=color, width=w, fill='white', tags=tag)
        canvas.create_line(self.x-10, self.y, self.x-5, self.y-8, self.x+5, self.y+8, self.x+10, self.y, smooth=True, width=2, fill=color, tags=tag)

    def draw_meter(self, canvas, tag, color, w, symbol):
        r = 18
        bg = '#e0f2fe' if symbol == 'V' else '#fef3c7'
        canvas.create_oval(self.x-r, self.y-r, self.x+r, self.y+r, outline=color, width=w, fill=bg, tags=tag)
        canvas.create_text(self.x, self.y, text=symbol, font=('Arial', 12, 'bold'), fill=color, tags=tag)
        rad = math.radians(self.rotation)
        ux, uy = math.cos(rad), math.sin(rad)
        canvas.create_text(self.x + ux*10, self.y + uy*10, text="+", font=('Arial', 7), fill=color, tags=tag)

    def draw_resistor(self, canvas, tag, color, w):
        rw, rh = 36, 12
        if self.rotation % 180 != 0: rw, rh = rh, rw
        canvas.create_rectangle(self.x-rw/2, self.y-rh/2, self.x+rw/2, self.y+rh/2, fill='white', outline=color, width=w, tags=tag)

    def draw_capacitor(self, canvas, tag, color, w):
        if self.rotation % 180 == 0:
            canvas.create_line(self.x-6, self.y-12, self.x-6, self.y+12, width=w, fill=color, tags=tag)
            canvas.create_line(self.x+6, self.y-12, self.x+6, self.y+12, width=w, fill=color, tags=tag)
        else:
            canvas.create_line(self.x-12, self.y-6, self.x+12, self.y-6, width=w, fill=color, tags=tag)
            canvas.create_line(self.x-12, self.y+6, self.x+12, self.y+6, width=w, fill=color, tags=tag)

    def draw_inductor(self, canvas, tag, color, w):
        length, arcs = 36, 3
        arc_w = length / arcs
        canvas.create_line(self.x, self.y, self.x, self.y, fill='', tags=tag) 
        if self.rotation == 0 or self.rotation == 180:
            start_x = self.x - length/2
            for i in range(arcs):
                canvas.create_arc(start_x + i*arc_w, self.y - 6, start_x + (i+1)*arc_w, self.y + 6,
                                start=0, extent=180, style=tk.ARC, outline=color, width=w, tags=tag)
        else:
            start_y = self.y - length/2
            for i in range(arcs):
                canvas.create_arc(self.x - 6, start_y + i*arc_w, self.x + 6, start_y + (i+1)*arc_w,
                                start=90, extent=180, style=tk.ARC, outline=color, width=w, tags=tag)

    def draw_ground(self, canvas, tag, color, w):
        rad = math.radians(self.rotation)
        tip_x, tip_y = self.x + 10 * math.cos(rad), self.y + 10 * math.sin(rad)
        px, py = -math.sin(rad), math.cos(rad)
        canvas.create_line(tip_x - 12*px, tip_y - 12*py, tip_x + 12*px, tip_y + 12*py, width=w, fill=color, tags=tag)
        tx2, ty2 = tip_x + 6*math.cos(rad), tip_y + 6*math.sin(rad)
        canvas.create_line(tx2 - 8*px, ty2 - 8*py, tx2 + 8*px, ty2 + 8*py, width=w, fill=color, tags=tag)
        tx3, ty3 = tip_x + 12*math.cos(rad), tip_y + 12*math.sin(rad)
        canvas.create_line(tx3 - 4*px, ty3 - 4*py, tx3 + 4*px, ty3 + 4*py, width=w, fill=color, tags=tag)

    def format_value(self):
        v = self.value
        if self.type == 'resistor': return Utils.format_eng(v, 'Ω')
        elif self.type == 'capacitor': return Utils.format_eng(v, 'F')
        elif self.type == 'inductor': return Utils.format_eng(v, 'H')
        elif self.type == 'voltmeter': return "Voltímetro"
        elif self.type == 'ammeter': return "Amperímetro"
        return f"{v}V"

class Wire:
    def __init__(self, x1, y1, x2, y2):
        self.x1, self.y1, self.x2, self.y2 = x1, y1, x2, y2
        self.is_selected = False

    def contains_point(self, px, py):
        points = Utils.get_manhattan_path(self.x1, self.y1, self.x2, self.y2)
        for i in range(len(points) - 1):
            p1 = points[i]
            p2 = points[i+1]
            dist = Utils.dist_point_line_segment(px, py, p1[0], p1[1], p2[0], p2[1])
            if dist < 15: return True
        return False
    
    def get_center_snap(self, px, py):
        length_sq = (self.x1 - self.x2)**2 + (self.y1 - self.y2)**2
        if length_sq < 2500: return None
        points = Utils.get_manhattan_path(self.x1, self.y1, self.x2, self.y2)
        for i in range(len(points) - 1):
            p1 = points[i]
            p2 = points[i+1]
            dist = Utils.dist_point_line_segment(px, py, p1[0], p1[1], p2[0], p2[1])
            if dist < 15:
                mid_x = (p1[0] + p2[0]) / 2
                mid_y = (p1[1] + p2[1]) / 2
                return (Utils.snap(mid_x), Utils.snap(mid_y))
        return None

    def draw(self, canvas, components):
        points = Utils.get_manhattan_path(self.x1, self.y1, self.x2, self.y2, components)
        coords = [c for p in points for c in p]
        fill_col = COLOR_WIRE_SELECTED if self.is_selected else COLOR_WIRE
        width = 3 if self.is_selected else 2
        canvas.create_line(coords, fill=fill_col, width=width, tags="wire", capstyle=tk.ROUND, joinstyle=tk.ROUND)
        r = 3
        canvas.create_oval(self.x1-r, self.y1-r, self.x1+r, self.y1+r, fill=fill_col, outline='', tags="wire")
        canvas.create_oval(self.x2-r, self.y2-r, self.x2+r, self.y2+r, fill=fill_col, outline='', tags="wire")

class TransientSolver:
    @staticmethod
    def step(components, wires, current_time, dt):
        nodes = []
        def get_node_id(x, y):
            for i, node_set in enumerate(nodes):
                if (x, y) in node_set: return i
            new_node_set = set()
            stack = [(x, y)]
            while stack:
                cx, cy = stack.pop()
                if (cx, cy) in new_node_set: continue
                new_node_set.add((cx, cy))
                for w in wires:
                    if abs(w.x1 - cx) < 5 and abs(w.y1 - cy) < 5: stack.append((w.x2, w.y2))
                    elif abs(w.x2 - cx) < 5 and abs(w.y2 - cy) < 5: stack.append((w.x1, w.y1))
            nodes.append(new_node_set)
            return len(nodes) - 1

        comp_nodes = []
        gnd_node = -1
        
        for comp in components:
            ports = comp.get_ports()
            c_nodes = []
            for px, py in ports:
                nid = get_node_id(px, py)
                c_nodes.append(nid)
                if comp.type == 'gnd': gnd_node = nid
            comp_nodes.append({'comp': comp, 'nodes': c_nodes})

        if gnd_node == -1: return None

        num_nodes = len(nodes)
        voltage_sources = [c for c in components if c.type in ['dc', 'ac', 'ammeter']]
        num_vs = len(voltage_sources)
        matrix_map = {}
        idx_counter = 0
        for i in range(num_nodes):
            if i != gnd_node:
                matrix_map[i] = idx_counter
                idx_counter += 1
        
        size = idx_counter + num_vs
        G = [[0.0] * size for _ in range(size)]
        I_rhs = [0.0] * size
        vs_idx = idx_counter
        
        for cn in comp_nodes:
            comp = cn['comp']
            nodes_idx = cn['nodes']
            if comp.type == 'gnd' or len(nodes_idx) < 2: continue
            
            n1, n2 = nodes_idx[0], nodes_idx[1]
            idx1 = matrix_map.get(n1, -1)
            idx2 = matrix_map.get(n2, -1)
            
            g_eq, i_eq = 0.0, 0.0
            
            # Algoritmo Backward Euler
            # Ajuste de robustez para valores pequenos
            safe_val = max(1e-12, comp.value)

            if comp.type == 'resistor':
                g_eq = 1.0 / safe_val
            elif comp.type == 'capacitor':
                g_eq = safe_val / dt
                i_eq = g_eq * comp.v_prev 
            elif comp.type == 'inductor':
                g_eq = dt / safe_val
                i_eq = -comp.i_prev 
            elif comp.type == 'voltmeter':
                g_eq = 1.0 / 1e12

            if comp.type in ['resistor', 'capacitor', 'inductor', 'voltmeter']:
                if idx1 != -1: G[idx1][idx1] += g_eq; I_rhs[idx1] += i_eq 
                if idx2 != -1: G[idx2][idx2] += g_eq; I_rhs[idx2] -= i_eq
                if idx1 != -1 and idx2 != -1: G[idx1][idx2] -= g_eq; G[idx2][idx1] -= g_eq

            elif comp.type in ['dc', 'ac', 'ammeter']:
                if idx1 != -1: G[vs_idx][idx1] = 1; G[idx1][vs_idx] = 1
                if idx2 != -1: G[vs_idx][idx2] = -1; G[idx2][vs_idx] = -1
                
                val = 0.0
                if comp.type == 'ammeter': val = 0.0
                elif comp.type == 'dc': val = comp.value
                elif comp.type == 'ac':
                    val = comp.value * math.sin(2 * math.pi * comp.freq * current_time) + comp.offset
                
                I_rhs[vs_idx] = val
                cn['vs_index'] = vs_idx
                vs_idx += 1

        try:
            solution = Solver.gauss(G, I_rhs)
        except: return None

        node_volts = {}
        for r, m in matrix_map.items(): node_volts[r] = solution[m]
        node_volts[gnd_node] = 0.0
        
        for cn in comp_nodes:
            comp = cn['comp']
            if comp.type == 'gnd' or len(cn['nodes']) < 2: continue
            
            v1 = node_volts.get(cn['nodes'][0], 0.0)
            v2 = node_volts.get(cn['nodes'][1], 0.0)
            v_drop = v1 - v2
            
            current = 0.0
            if comp.type == 'resistor': current = v_drop / max(1e-12, comp.value)
            elif comp.type == 'capacitor': current = comp.value * (v_drop - comp.v_prev) / dt
            elif comp.type == 'inductor': current = comp.i_prev + (v_drop * dt / max(1e-12, comp.value))
            elif comp.type in ['dc', 'ac', 'ammeter']:
                idx = cn.get('vs_index', -1)
                if idx != -1: current = solution[idx]
            
            comp.v_prev = v_drop
            comp.i_prev = current
            comp.res_v = v_drop
            comp.res_i = current
            
        return True

class Solver:
    @staticmethod
    def solve_circuit(components, wires, frequency=0, is_ac=False, source_phase=0):
        for c in components: 
            c.measured_result = None
            c.v_prev = 0.0; c.i_prev = 0.0

        nodes = []
        def get_node_id(x, y):
            for i, node_set in enumerate(nodes):
                if (x, y) in node_set: return i
            new_node_set = set()
            stack = [(x, y)]
            while stack:
                cx, cy = stack.pop()
                if (cx, cy) in new_node_set: continue
                new_node_set.add((cx, cy))
                for w in wires:
                    if abs(w.x1 - cx) < 5 and abs(w.y1 - cy) < 5: stack.append((w.x2, w.y2))
                    elif abs(w.x2 - cx) < 5 and abs(w.y2 - cy) < 5: stack.append((w.x1, w.y1))
            nodes.append(new_node_set)
            return len(nodes) - 1

        comp_nodes = []
        gnd_node = -1
        for comp in components:
            ports = comp.get_ports()
            c_nodes = []
            for px, py in ports:
                nid = get_node_id(px, py)
                c_nodes.append(nid)
                if comp.type == 'gnd': gnd_node = nid
            comp_nodes.append({'comp': comp, 'nodes': c_nodes})

        if gnd_node == -1: return "Erro: GND necessário."

        num_nodes = len(nodes)
        voltage_sources = [c for c in components if c.type in ['dc', 'ac', 'ammeter']]
        num_vs = len(voltage_sources)
        matrix_map = {}
        idx_counter = 0
        for i in range(num_nodes):
            if i != gnd_node:
                matrix_map[i] = idx_counter
                idx_counter += 1
        
        size = idx_counter + num_vs
        G = [[0j] * size for _ in range(size)]
        I = [0j] * size
        vs_idx = idx_counter
        w_ang = 2 * math.pi * frequency if is_ac else 0
        
        for cn in comp_nodes:
            comp = cn['comp']
            nodes_idx = cn['nodes']
            if comp.type == 'gnd' or len(nodes_idx) < 2: continue
            
            admittance = 0
            if comp.type == 'resistor': admittance = 1.0 / comp.value
            elif comp.type == 'inductor':
                if is_ac: admittance = 1.0 / complex(0, w_ang * comp.value)
                else: admittance = 1e9
            elif comp.type == 'capacitor':
                if is_ac: admittance = complex(0, w_ang * comp.value)
                else: admittance = 1e-9
            elif comp.type == 'voltmeter': admittance = 1e-12

            n1, n2 = nodes_idx[0], nodes_idx[1]
            idx1, idx2 = matrix_map.get(n1, -1), matrix_map.get(n2, -1)

            if comp.type in ['resistor', 'inductor', 'capacitor', 'voltmeter']:
                if idx1 != -1: G[idx1][idx1] += admittance; G[idx1][idx2] -= admittance
                if idx2 != -1: G[idx2][idx2] += admittance; G[idx2][idx1] -= admittance
            elif comp.type in ['dc', 'ac', 'ammeter']:
                if idx1 != -1: G[vs_idx][idx1] = 1; G[idx1][vs_idx] = 1
                if idx2 != -1: G[vs_idx][idx2] = -1; G[idx2][vs_idx] = -1
                
                val = 0j
                if comp.type == 'ammeter': val = 0
                else:
                    if is_ac:
                        if comp.type == 'dc': val = 0
                        else: val = cmath.rect(comp.value, math.radians(source_phase))
                    else:
                        if comp.type == 'ac': val = 0
                        else: val = comp.value
                I[vs_idx] = val
                cn['vs_index'] = vs_idx
                vs_idx += 1

        try:
            solution = Solver.gauss(G, I)
        except: return "Erro na Matriz."

        node_voltages = {}
        for r, m in matrix_map.items(): node_voltages[r] = solution[m]
        node_voltages[gnd_node] = 0j
        
        results = f"Análise {'AC' if is_ac else 'DC'}:\n"
        for cn in comp_nodes:
            comp = cn['comp']
            if comp.type == 'gnd' or len(cn['nodes']) < 2: continue
            v1, v2 = node_voltages.get(cn['nodes'][0], 0j), node_voltages.get(cn['nodes'][1], 0j)
            v_drop = v1 - v2
            
            comp_name = f"{comp.type.upper()} {comp.id}"
            if comp.type == 'voltmeter': 
                comp_name = f"VOLT {comp.id}"
                mag = abs(v_drop)
                ang = math.degrees(cmath.phase(v_drop))
                comp.measured_result = f"{mag:.2f}V ∠{ang:.1f}°" if is_ac else f"{mag:.4f}V"
                results += f"{comp_name}: {comp.measured_result}\n"
            
            elif comp.type == 'ammeter':
                comp_name = f"AMP {comp.id}"
                idx = cn.get('vs_index', -1)
                curr = solution[idx] if idx != -1 else 0j
                mag = abs(curr)
                ang = math.degrees(cmath.phase(curr))
                fmt = Utils.format_eng(mag, 'A')
                comp.measured_result = f"{fmt} ∠{ang:.1f}°" if is_ac else fmt
                results += f"{comp_name}: {comp.measured_result}\n"
            
            else:
                v_mag = abs(v_drop)
                v_ang = math.degrees(cmath.phase(v_drop))
                
                current = 0j
                if comp.type in ['resistor', 'inductor', 'capacitor']:
                    z = 0
                    if comp.type == 'resistor': z = comp.value
                    elif comp.type == 'inductor': z = complex(0, w_ang * comp.value) if is_ac else 1e-9
                    elif comp.type == 'capacitor': z = complex(0, -1/(w_ang * comp.value)) if is_ac and w_ang>0 else 1e9
                    
                    if z != 0: current = v_drop / z
                
                elif comp.type in ['dc', 'ac']:
                    idx = cn.get('vs_index', -1)
                    if idx != -1: current = solution[idx]

                i_mag = abs(current)
                i_ang = math.degrees(cmath.phase(current))
                
                # CORREÇÃO: Formatação adequada para Log (evita 0.00V)
                disp_v = Utils.format_eng(v_mag, 'V')
                disp_i = Utils.format_eng(i_mag, 'A')
                results += f"[{comp_name}]\n V: {disp_v}\n I: {disp_i}\n"

        return results

    @staticmethod
    def gauss(A, B):
        n = len(A)
        for i in range(n):
            pivot = i
            for k in range(i+1, n):
                if abs(A[k][i]) > abs(A[pivot][i]): pivot = k
            A[i], A[pivot] = A[pivot], A[i]
            B[i], B[pivot] = B[pivot], B[i]
            
            div = A[i][i]
            if abs(div) < 1e-12: continue
            for k in range(i+1, n):
                fac = A[k][i] / div
                B[k] -= fac * B[i]
                for j in range(i, n): A[k][j] -= fac * A[i][j]
        X = [0] * n
        for i in range(n-1, -1, -1):
            sum_ax = sum(A[i][j] * X[j] for j in range(i+1, n))
            if abs(A[i][i]) > 1e-12: X[i] = (B[i] - sum_ax) / A[i][i]
        return X

# --- Osciloscópio Aprimorado (Trigger Corrigido e DC) ---
class OscilloscopeWindow:
    def __init__(self, master, simulator):
        self.master = master
        self.sim = simulator
        self.window = tk.Toplevel(master)
        self.window.title("Osciloscópio Transiente")
        self.window.geometry("1000x700")
        self.window.configure(bg="#1e1e1e")
        
        if not HAS_MATPLOTLIB: return

        self.target = self.sim.selected_component
        if not self.target:
            self.ask_target()
        
        self.update_title()

        ctrl_frame = tk.Frame(self.window, bg="#333")
        ctrl_frame.pack(fill=tk.X, pady=5)
        
        self.btn_run = tk.Button(ctrl_frame, text="▶ START", command=self.toggle_run, bg="green", fg="white", font=('Segoe UI', 9, 'bold'))
        self.btn_run.pack(side=tk.LEFT, padx=10)
        
        self.btn_reset = tk.Button(ctrl_frame, text="⟲ RESET", command=self.reset_sim, bg="#f59e0b", fg="white", font=('Segoe UI', 9, 'bold'))
        self.btn_reset.pack(side=tk.LEFT, padx=10)
        
        tk.Button(ctrl_frame, text="🔍 Selecionar Alvo", command=self.ask_target, bg="#6366f1", fg="white", font=('Segoe UI', 9)).pack(side=tk.LEFT, padx=10)

        tk.Label(ctrl_frame, text="Time/Div:", bg="#333", fg="white").pack(side=tk.LEFT, padx=5)
        self.timebase_options = ['1ms', '5ms', '10ms', '20ms', '50ms', '100ms', '200ms', '500ms', '1s']
        self.combo_time = ttk.Combobox(ctrl_frame, values=self.timebase_options, width=8)
        self.combo_time.set('20ms') 
        self.combo_time.pack(side=tk.LEFT, padx=5)
        self.combo_time.bind("<<ComboboxSelected>>", self.on_timebase_change)
        
        self.chk_trigger_var = tk.BooleanVar(value=True) 
        tk.Checkbutton(ctrl_frame, text="Trigger (Auto)", variable=self.chk_trigger_var, bg="#333", fg="white", selectcolor="#444").pack(side=tk.LEFT, padx=15)

        self.running = False
        self.current_time = 0.0
        self.dt = 0.0001
        self.time_window = 0.02
        self.buffer_size = 2000
        
        self.raw_v = deque(maxlen=self.buffer_size * 3)
        self.raw_i = deque(maxlen=self.buffer_size * 3)
        self.raw_t = deque(maxlen=self.buffer_size * 3)

        self.fig = plt.Figure(figsize=(8, 6), dpi=100)
        self.fig.patch.set_facecolor('#1e1e1e')
        self.ax1 = self.fig.add_subplot(211)
        self.ax2 = self.fig.add_subplot(212, sharex=self.ax1)
        
        self.line_v, = self.ax1.plot([], [], color='yellow', lw=1.5)
        self.line_i, = self.ax2.plot([], [], color='cyan', lw=1.5)
        
        self.setup_axes()
        
        self.canvas_fig = FigureCanvasTkAgg(self.fig, master=self.window)
        self.canvas_fig.get_tk_widget().pack(fill=tk.BOTH, expand=True)
        
        self.canvas_fig.mpl_connect("motion_notify_event", self.on_hover)
        self.cursor_text = self.ax1.text(0.02, 0.95, "", transform=self.ax1.transAxes, color="white", fontsize=9)
        
        # IMPORTANTE: blit=False permite que os eixos (Y-Lim) sejam atualizados corretamente para DC
        self.ani = FuncAnimation(self.fig, self.update_plot, interval=30, blit=False)
        self.reset_sim()

    def ask_target(self):
        if not self.sim.components:
            messagebox.showinfo("Info", "Nenhum componente no circuito.")
            return

        select_win = tk.Toplevel(self.window)
        select_win.title("Selecionar Alvo")
        select_win.geometry("300x400")
        
        lbl = tk.Label(select_win, text="Escolha o componente para medir:")
        lbl.pack(pady=5)
        
        listbox = tk.Listbox(select_win, selectmode=tk.SINGLE)
        listbox.pack(fill=tk.BOTH, expand=True, padx=10, pady=5)
        
        comps = [c for c in self.sim.components if c.type != 'gnd']
        for c in comps:
            listbox.insert(tk.END, c.get_name())
            
        def confirm():
            sel = listbox.curselection()
            if sel:
                idx = sel[0]
                self.target = comps[idx]
                self.update_title()
                self.reset_sim()
                select_win.destroy()
                
        btn = tk.Button(select_win, text="Confirmar", command=confirm)
        btn.pack(pady=10)

    def update_title(self):
        if self.target:
            self.window.title(f"Osciloscópio - {self.target.get_name()}")
        else:
            self.window.title("Osciloscópio - Nenhum alvo selecionado")

    def setup_axes(self):
        for ax in [self.ax1, self.ax2]:
            ax.set_facecolor('black')
            ax.grid(True, color='#004400', linestyle='--', linewidth=0.5)
            ax.spines['bottom'].set_color('white')
            ax.spines['top'].set_color('white')
            ax.spines['left'].set_color('white')
            ax.spines['right'].set_color('white')
            ax.tick_params(axis='x', colors='white')
            ax.tick_params(axis='y', colors='white')
        self.ax1.set_ylabel("Voltage (V)", color='yellow')
        self.ax2.set_ylabel("Current (A)", color='cyan')
        self.ax2.set_xlabel("Time (s)", color='white')

    def on_timebase_change(self, event):
        val_str = self.combo_time.get()
        val = Utils.parse_value(val_str)
        if val > 0:
            self.time_window = val
            # Ajuste de dt para estabilidade
            if self.time_window > 0.2: self.dt = 0.0005 
            elif self.time_window > 0.05: self.dt = 0.0002
            else: self.dt = 0.00005
            
            points_needed = int(self.time_window / self.dt)
            self.buffer_size = points_needed
            self.raw_v = deque(maxlen=points_needed * 3)
            self.raw_i = deque(maxlen=points_needed * 3)
            self.raw_t = deque(maxlen=points_needed * 3)
            self.reset_sim()

    def toggle_run(self):
        self.running = not self.running
        self.btn_run.config(text="⏸ STOP" if self.running else "▶ START", bg="red" if self.running else "green")

    def reset_sim(self):
        self.raw_v.clear()
        self.raw_i.clear()
        self.raw_t.clear()
        self.current_time = 0.0
        for c in self.sim.components:
            c.v_prev = 0.0
            c.i_prev = 0.0
        
        self.line_v.set_data([], [])
        self.line_i.set_data([], [])
        self.ax1.set_xlim(0, self.time_window)
        self.ax2.set_xlim(0, self.time_window)
        self.ax1.set_ylim(-1, 1)
        self.ax2.set_ylim(-1, 1)
        self.canvas_fig.draw()

    def on_hover(self, event):
        if event.inaxes == self.ax1 or event.inaxes == self.ax2:
            x, y = event.xdata, event.ydata
            if x is not None and y is not None:
                self.cursor_text.set_text(f"t={x*1000:.1f}ms\nVal={y:.3f}")
                
    def get_trigger_index(self, values):
        data = list(values)
        if len(data) < self.buffer_size: return -1

        min_v, max_v = min(data), max(data)
        
        # Correção para DC: Se o sinal for flat (diferença desprezível), não triga.
        if abs(max_v - min_v) < 1e-6:
            return -1

        # Auto-Level Trigger: Ponto médio
        level = (max_v + min_v) / 2
        
        latest_valid_start = len(data) - self.buffer_size
        search_limit = max(0, latest_valid_start - self.buffer_size)

        # Procura borda de subida no meio da onda
        for i in range(latest_valid_start, search_limit, -1):
            if data[i] >= level and data[i-1] < level:
                return i
        return -1

    def update_plot(self, frame):
        if not self.running or not self.target: 
            return self.line_v, self.line_i
        
        steps_per_frame = max(1, int(self.buffer_size / 20)) 
        
        for _ in range(steps_per_frame):
            self.current_time += self.dt
            eff_dt = self.dt
            if self.target.type in ['inductor', 'capacitor'] and self.target.value < 1e-3:
                 eff_dt = self.dt / 5
            
            ok = TransientSolver.step(self.sim.components, self.sim.wires, self.current_time, eff_dt)
            if not ok: self.running = False; break
            
            self.raw_t.append(self.current_time)
            self.raw_v.append(self.target.res_v.real if isinstance(self.target.res_v, complex) else self.target.res_v)
            self.raw_i.append(self.target.res_i.real if isinstance(self.target.res_i, complex) else self.target.res_i)

        if len(self.raw_t) < self.buffer_size:
            return self.line_v, self.line_i

        display_t = []
        display_v = []
        display_i = []
        
        # Lógica Trigger vs Roll (Suporte a DC)
        if self.chk_trigger_var.get():
            trig_idx = self.get_trigger_index(self.raw_v)
            if trig_idx != -1:
                # Trigger encontrado: Trava a onda
                start = trig_idx
                end = start + self.buffer_size
                base_t = self.raw_t[start]
                display_t = [t - base_t for t in list(self.raw_t)[start:end]]
                display_v = list(self.raw_v)[start:end]
                display_i = list(self.raw_i)[start:end]
            else:
                # Fallback (DC ou sem trigger): Roll Mode
                display_t = [t - self.raw_t[-self.buffer_size] for t in list(self.raw_t)[-self.buffer_size:]]
                display_v = list(self.raw_v)[-self.buffer_size:]
                display_i = list(self.raw_i)[-self.buffer_size:]
        else:
            display_t = [t - self.raw_t[-self.buffer_size] for t in list(self.raw_t)[-self.buffer_size:]]
            display_v = list(self.raw_v)[-self.buffer_size:]
            display_i = list(self.raw_i)[-self.buffer_size:]

        # Correção de Escala (Evita piscadas em DC)
        if display_v:
            min_v, max_v = min(display_v), max(display_v)
            diff_v = max_v - min_v
            if diff_v < 1e-6: diff_v = 1.0 # Margem mínima para DC
            margin_v = diff_v * 0.1
            self.ax1.set_ylim(min_v - margin_v, max_v + margin_v)
            self.line_v.set_data(display_t, display_v)
            
            min_i, max_i = min(display_i), max(display_i)
            diff_i = max_i - min_i
            if diff_i < 1e-6: diff_i = 1.0 # Margem mínima para DC
            margin_i = diff_i * 0.1
            self.ax2.set_ylim(min_i - margin_i, max_i + margin_i)
            self.line_i.set_data(display_t, display_i)

        return self.line_v, self.line_i

class CircuitSimulator:
    def __init__(self, root):
        self.root = root
        self.root.title("Simulador de Circuitos")
        self.root.geometry("1400x900")
        self.components, self.wires, self.history = [], [], []
        self.selected_component = None
        self.selected_wire = None
        self.selected_tool = 'move'
        self.wire_start_node = None
        self.clicked_wire_segment = None
        self.component_id_counter = 0
        self.drag_state = {"active": False, "item": None, "off_x": 0, "off_y": 0}
        self.show_values = True
        self.setup_ui()

    def setup_ui(self):
        top = tk.Frame(self.root, bg='white', height=50, bd=1, relief=tk.RAISED)
        top.pack(side=tk.TOP, fill=tk.X)
        top.pack_propagate(False)
        tk.Label(top, text="⚡ Simulador de Circuitos", font=('Segoe UI', 14, 'bold'), fg='#4338ca', bg='white').pack(side=tk.LEFT, padx=15)
        
        btn_cfg = {'font': ('Segoe UI', 9, 'bold'), 'bd': 0, 'cursor': 'hand2', 'padx': 15, 'pady': 5}
        tk.Button(top, text="✋ Mover", command=lambda: self.select_tool('move'), bg='#f3f4f6', fg='#374151', **btn_cfg).pack(side=tk.LEFT, padx=20)
        
        if HAS_MATPLOTLIB:
            tk.Button(top, text="📈 Osciloscópio Transiente", command=self.open_oscilloscope, bg='#7c3aed', fg='white', **btn_cfg).pack(side=tk.RIGHT, padx=10, pady=8)
            
        tk.Button(top, text="▶ SIMULAR (Estático)", command=self.run_static_sim, bg='#16a34a', fg='white', **btn_cfg).pack(side=tk.RIGHT, padx=10, pady=8)
        tk.Button(top, text="🗑 LIMPAR", command=self.clear_all, bg='#dc2626', fg='white', **btn_cfg).pack(side=tk.RIGHT, padx=5, pady=8)
        tk.Button(top, text="↩ Desfazer", command=self.undo, bg='#f59e0b', fg='white', **btn_cfg).pack(side=tk.RIGHT, padx=5, pady=8)

        main = tk.Frame(self.root)
        main.pack(fill=tk.BOTH, expand=True)
        self.toolbar = tk.Frame(main, bg='white', width=220, bd=1, relief=tk.RIDGE)
        self.toolbar.pack(side=tk.LEFT, fill=tk.Y)
        self.toolbar.pack_propagate(False)
        self.setup_toolbar()

        cv_frame = tk.Frame(main, bg='#f3f4f6')
        cv_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        self.canvas = tk.Canvas(cv_frame, bg='white', highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True, padx=20, pady=20)
        
        self.canvas.bind('<Button-1>', self.on_click)
        self.canvas.bind('<B1-Motion>', self.on_drag)
        self.canvas.bind('<ButtonRelease-1>', self.on_release)
        self.canvas.bind('<Motion>', self.on_move)
        self.canvas.bind('<Double-Button-1>', self.on_double_click)
        
        self.root.bind('<r>', lambda e: self.select_tool('resistor'))
        self.root.bind('<c>', lambda e: self.select_tool('capacitor'))
        self.root.bind('<l>', lambda e: self.select_tool('inductor'))
        self.root.bind('<g>', lambda e: self.select_tool('gnd'))
        self.root.bind('<w>', lambda e: self.select_tool('wire'))
        self.root.bind('<v>', lambda e: self.select_tool('voltmeter'))
        self.root.bind('<a>', lambda e: self.select_tool('ammeter'))
        self.root.bind('<space>', lambda e: self.select_tool('move'))
        self.root.bind('<Escape>', lambda e: self.select_tool('move'))
        self.root.bind('<p>', lambda e: self.rotate_selection())
        self.root.bind('<o>', lambda e: self.toggle_values())
        self.root.bind('<Delete>', lambda e: self.delete_selection())
        self.root.bind('<Control-z>', lambda e: self.undo())
        self.draw_grid()

    def setup_toolbar(self):
        lbl_cfg = {'font': ('Segoe UI', 10, 'bold'), 'bg': 'white', 'fg': '#6b7280', 'anchor': 'w'}
        tk.Label(self.toolbar, text="COMPONENTES", **lbl_cfg).pack(fill=tk.X, padx=10, pady=(15, 5))
        self.btns = {}
        tools = [
            ('wire', 'Fio (W)', '#374151'),
            ('dc', 'Fonte DC', '#ef4444'),
            ('ac', 'Fonte AC', '#3b82f6'),
            ('resistor', 'Resistor (R)', '#eab308'),
            ('capacitor', 'Capacitor (C)', '#8b5cf6'),
            ('inductor', 'Indutor (L)', '#10b981'),
            ('gnd', 'Terra (G)', '#000000'),
            ('voltmeter', 'Voltímetro (V)', '#0ea5e9'),
            ('ammeter', 'Amperímetro (A)', '#f59e0b')
        ]
        for tid, txt, col in tools:
            f = tk.Frame(self.toolbar, bg='white')
            f.pack(fill=tk.X, padx=8, pady=2)
            b = tk.Button(f, text=txt, command=lambda t=tid: self.select_tool(t),
                          font=('Segoe UI', 9), bg='white', fg='#1f2937', relief=tk.FLAT, anchor='w', padx=10)
            b.pack(side=tk.LEFT, fill=tk.X, expand=True)
            tk.Frame(f, bg=col, width=4).pack(side=tk.LEFT, fill=tk.Y)
            self.btns[tid] = b

        tk.Label(self.toolbar, text="AÇÕES", **lbl_cfg).pack(fill=tk.X, padx=10, pady=(20, 5))
        act_style = {'font': ('Segoe UI', 9), 'bg': '#f8fafc', 'relief': tk.GROOVE, 'bd': 1}
        self.btn_rot = tk.Button(self.toolbar, text="⟳ Rotacionar (P)", command=self.rotate_selection, state='disabled', **act_style)
        self.btn_rot.pack(fill=tk.X, padx=10, pady=2)
        self.btn_hide = tk.Button(self.toolbar, text="👁 Ocultar Val. (O)", command=self.toggle_values, **act_style)
        self.btn_hide.pack(fill=tk.X, padx=10, pady=2)
        self.btn_del = tk.Button(self.toolbar, text="❌ Excluir (Del)", command=self.delete_selection, state='disabled', **act_style)
        self.btn_del.pack(fill=tk.X, padx=10, pady=2)
        tk.Label(self.toolbar, text="LOG", **lbl_cfg).pack(fill=tk.X, padx=10, pady=(20, 5))
        self.log = tk.Text(self.toolbar, height=20, font=('Consolas', 8), bg='#f1f5f9', bd=0, padx=5, pady=5)
        self.log.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))

    def save_state(self):
        state = {'components': copy.deepcopy(self.components), 'wires': copy.deepcopy(self.wires), 'id_counter': self.component_id_counter}
        self.history.append(state)
        if len(self.history) > 30: self.history.pop(0)

    def undo(self):
        if not self.history: return
        state = self.history.pop()
        self.components, self.wires, self.component_id_counter = state['components'], state['wires'], state['id_counter']
        self.selected_component = None
        self.selected_wire = None
        self.redraw()
        
    def toggle_values(self):
        self.show_values = not self.show_values
        self.redraw()

    def draw_grid(self):
        self.canvas.delete('grid')
        width = self.canvas.winfo_width()
        height = self.canvas.winfo_height()
        if width == 1: width, height = 2000, 1500
        for x in range(0, width, GRID_SIZE):
            for y in range(0, height, GRID_SIZE):
                self.canvas.create_oval(x-1, y-1, x+1, y+1, fill='#e5e7eb', outline='', tags='grid')
        self.canvas.tag_lower('grid')

    def select_tool(self, tool):
        self.selected_tool = tool
        self.wire_start_node = None
        self.clicked_wire_segment = None
        if tool != 'move': self.deselect()
        for t, b in self.btns.items(): b.config(bg='white', font=('Segoe UI', 9))
        if tool in self.btns: self.btns[tool].config(bg='#eff6ff', font=('Segoe UI', 9, 'bold'))

    def on_move(self, e):
        any_hover = False
        for c in reversed(self.components):
            hover = c.contains_point(e.x, e.y)
            if hover != c.is_hovered:
                c.is_hovered = hover
                self.redraw()
            if hover: any_hover = True
        
        cursor = 'arrow'
        self.canvas.delete('ov')
        
        if self.selected_tool == 'move' or self.selected_tool == 'wire':
            if any_hover: cursor = 'hand2'
            port = self.get_closest_port(e.x, e.y)
            if port: 
                cursor = 'crosshair'
                self.canvas.create_oval(port[0]-5, port[1]-5, port[0]+5, port[1]+5, fill=COLOR_PORT_HOVER, tags='ov')
            else:
                for w in self.wires:
                    if w.contains_point(e.x, e.y):
                        snap_pt = w.get_center_snap(e.x, e.y)
                        if snap_pt:
                            cursor = 'crosshair'
                            self.canvas.create_oval(snap_pt[0]-4, snap_pt[1]-4, snap_pt[0]+4, snap_pt[1]+4, fill=COLOR_WIRE_HOVER, tags='ov')
                        break
        elif self.selected_tool not in ['move', 'wire']: cursor = 'plus'
        self.canvas.config(cursor=cursor)

        if self.wire_start_node:
            self.redraw()
            sx, sy = self.wire_start_node
            ex, ey = Utils.snap(e.x), Utils.snap(e.y)
            for w in self.wires:
                 if w.contains_point(e.x, e.y):
                    snap_pt = w.get_center_snap(e.x, e.y)
                    if snap_pt: ex, ey = snap_pt; break
            points = Utils.get_manhattan_path(sx, sy, ex, ey, self.components)
            coords = [c for p in points for c in p]
            self.canvas.create_line(coords, fill='#9ca3af', width=2, dash=(4, 2))

    def on_click(self, e):
        sx, sy = Utils.snap(e.x), Utils.snap(e.y)
        port_clicked = self.get_closest_port(e.x, e.y)
        wire_snap_point = None
        clicked_wire = None
        
        if not port_clicked:
            for w in self.wires:
                if w.contains_point(e.x, e.y):
                    snap_pt = w.get_center_snap(e.x, e.y)
                    if snap_pt: wire_snap_point, clicked_wire = snap_pt, w; break

        if (self.selected_tool == 'wire' or self.selected_tool == 'move'):
            if port_clicked:
                if self.wire_start_node:
                    if port_clicked != self.wire_start_node:
                        self.save_state()
                        self.wires.append(Wire(self.wire_start_node[0], self.wire_start_node[1], port_clicked[0], port_clicked[1]))
                        if self.clicked_wire_segment:
                            self.wires.remove(self.clicked_wire_segment)
                            w1 = Wire(self.clicked_wire_segment.x1, self.clicked_wire_segment.y1, self.wire_start_node[0], self.wire_start_node[1])
                            w2 = Wire(self.wire_start_node[0], self.wire_start_node[1], self.clicked_wire_segment.x2, self.clicked_wire_segment.y2)
                            self.wires.append(w1); self.wires.append(w2)
                            self.clicked_wire_segment = None
                        self.wire_start_node = None
                        self.redraw()
                    return
                else: self.wire_start_node = port_clicked; return
            elif wire_snap_point:
                if self.wire_start_node:
                    self.save_state()
                    self.wires.remove(clicked_wire)
                    w_target_1 = Wire(clicked_wire.x1, clicked_wire.y1, wire_snap_point[0], wire_snap_point[1])
                    w_target_2 = Wire(wire_snap_point[0], wire_snap_point[1], clicked_wire.x2, clicked_wire.y2)
                    self.wires.append(w_target_1); self.wires.append(w_target_2)
                    new_wire = Wire(self.wire_start_node[0], self.wire_start_node[1], wire_snap_point[0], wire_snap_point[1])
                    self.wires.append(new_wire)
                    if self.clicked_wire_segment:
                        self.wires.remove(self.clicked_wire_segment)
                        w_origin_1 = Wire(self.clicked_wire_segment.x1, self.clicked_wire_segment.y1, self.wire_start_node[0], self.wire_start_node[1])
                        w_origin_2 = Wire(self.wire_start_node[0], self.wire_start_node[1], self.clicked_wire_segment.x2, self.clicked_wire_segment.y2)
                        self.wires.append(w_origin_1); self.wires.append(w_origin_2)
                        self.clicked_wire_segment = None
                    self.wire_start_node = None
                    self.redraw()
                    return
                else: self.wire_start_node = wire_snap_point; self.clicked_wire_segment = clicked_wire; return
        
        if self.wire_start_node:
            self.wire_start_node = None; self.clicked_wire_segment = None; self.redraw(); return

        if self.selected_tool == 'move':
            comp_target = next((c for c in reversed(self.components) if c.contains_point(e.x, e.y)), None)
            if comp_target:
                self.save_state()
                self.select_comp(comp_target)
                self.drag_state = {"active": True, "item": comp_target, "off_x": comp_target.x - e.x, "off_y": comp_target.y - e.y}
                return
            wire_target = None
            for w in self.wires:
                if w.contains_point(e.x, e.y): wire_target = w; break
            if wire_target: self.select_wire(wire_target)
            else: self.deselect()
            return

        if self.selected_tool not in ['move', 'wire']:
            comp = Component(self.selected_tool, sx, sy, 0.0, self.component_id_counter)
            if not self.ask_component_values(comp): return
            self.save_state()
            self.component_id_counter += 1
            self.components.append(comp)
            self.select_tool('move')
            self.select_comp(comp)
            self.redraw()

    def ask_component_values(self, comp):
        if comp.type == 'ac':
            v_str = simpledialog.askstring("Fonte AC", "Tensão Pico-a-Pico (Vpp):\n(Ex: 12, 120, 1k)", parent=self.root)
            if v_str is None: return False
            user_val = Utils.parse_value(v_str)
            comp.value = user_val / 2.0
            f_str = simpledialog.askstring("AC", "Frequência (Hz):", initialvalue=str(comp.freq), parent=self.root)
            if f_str is None: return False
            comp.freq = Utils.parse_value(f_str)
            return True
        elif comp.type not in ['gnd', 'voltmeter', 'ammeter']:
            labels = {'dc': "Tensão DC", 'resistor': "Resistência", 'capacitor': "Capacitância", 'inductor': "Indutância"}
            lbl = labels.get(comp.type, f"Valor")
            init = str(comp.value) if comp.value != 0 else ""
            v_str = simpledialog.askstring("Valor", f"{lbl}:\n(Ex: 10k, 100u, 4.7m)", initialvalue=init, parent=self.root)
            if v_str is None: return False
            comp.value = Utils.parse_value(v_str)
            return True
        return True

    def on_double_click(self, e):
        target = next((c for c in reversed(self.components) if c.contains_point(e.x, e.y)), None)
        if target:
            self.save_state()
            if self.ask_component_values(target): self.run_static_sim(); self.redraw()
            else: self.history.pop()

    def on_drag(self, e):
        if self.selected_tool == 'move' and self.drag_state["active"]:
            c, nx, ny = self.drag_state["item"], Utils.snap(e.x + self.drag_state["off_x"]), Utils.snap(e.y + self.drag_state["off_y"])
            if nx != c.x or ny != c.y:
                old_p = c.get_ports()
                c.x, c.y = nx, ny
                for i, p in enumerate(c.get_ports()):
                    if i >= len(old_p): break
                    for w in self.wires:
                        if abs(w.x1-old_p[i][0])<2 and abs(w.y1-old_p[i][1])<2: w.x1, w.y1 = p
                        if abs(w.x2-old_p[i][0])<2 and abs(w.y2-old_p[i][1])<2: w.x2, w.y2 = p
                self.redraw()

    def on_release(self, e): self.drag_state["active"] = False

    def get_closest_port(self, x, y):
        min_d, res = 25, None
        for c in self.components:
            for p in c.get_ports():
                d = math.hypot(x-p[0], y-p[1])
                if d < min_d: min_d, res = d, p
        return res

    def select_comp(self, c):
        self.deselect()
        self.selected_component = c
        self.btn_rot.config(state='normal')
        self.btn_del.config(state='normal')
        self.redraw()
        
    def select_wire(self, w):
        self.deselect()
        self.selected_wire = w
        w.is_selected = True
        self.btn_del.config(state='normal')
        self.redraw()

    def deselect(self):
        self.selected_component = None
        if self.selected_wire: self.selected_wire.is_selected = False; self.selected_wire = None
        self.btn_rot.config(state='disabled')
        self.btn_del.config(state='disabled')
        self.redraw()

    def rotate_selection(self):
        if self.selected_component:
            self.save_state()
            op = self.selected_component.get_ports()
            self.selected_component.rotation = (self.selected_component.rotation + 90) % 360
            np = self.selected_component.get_ports()
            for i in range(len(op)):
                for w in self.wires:
                    if abs(w.x1-op[i][0])<2 and abs(w.y1-op[i][1])<2: w.x1, w.y1 = np[i]
                    if abs(w.x2-op[i][0])<2 and abs(w.y2-op[i][1])<2: w.x2, w.y2 = np[i]
            self.redraw()

    def delete_selection(self):
        self.save_state()
        if self.selected_component:
            ports = self.selected_component.get_ports()
            self.wires = [w for w in self.wires if not any(math.hypot(w.x1-p[0], w.y1-p[1])<5 or math.hypot(w.x2-p[0], w.y2-p[1])<5 for p in ports)]
            self.components.remove(self.selected_component)
        elif self.selected_wire:
            self.wires.remove(self.selected_wire)
        self.deselect()

    def clear_all(self):
        self.save_state()
        self.components.clear()
        self.wires.clear()
        self.deselect()
        self.redraw()

    def redraw(self):
        self.canvas.delete('all')
        self.draw_grid()
        for w in self.wires: w.draw(self.canvas, self.components)
        for c in self.components: c.draw(self.canvas, self.show_values, c == self.selected_component)

    def run_static_sim(self):
        ac_comps = [c for c in self.components if c.type == 'ac']
        has_ac = len(ac_comps) > 0
        f = ac_comps[0].freq if has_ac else 60
        self.last_freq = f
        res = Solver.solve_circuit(self.components, self.wires, f, has_ac, 0)
        self.log.delete(1.0, tk.END)
        self.log.insert(tk.END, res)
        self.redraw()

    def open_oscilloscope(self):
        OscilloscopeWindow(self.root, self)

if __name__ == '__main__':
    root = tk.Tk()
    app = CircuitSimulator(root)
    root.mainloop()