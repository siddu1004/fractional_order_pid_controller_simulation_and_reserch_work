/**
 * ==========================================================================
 * FRACTIONAL-ORDER FLIGHT REVIEW - CORE APPLICATION TYPESCRIPT
 * ==========================================================================
 */

export interface LensConfig {
  labels: string[];
  caption: string;
}

export interface SimulatorConfig {
  kp: number;
  ki: number;
  kd: number;
  alpha: number; // Fractional order
  faultRatio: number; // 0.0 to 1.0
}

export class AppController {
  private currentLens: 'state' | 'block' | 'graph' = 'state';
  private currentTheme: 'dark' | 'light' = 'dark';
  private simConfig: SimulatorConfig = {
    kp: 15.0,
    ki: 4.5,
    kd: 3.2,
    alpha: 0.95,
    faultRatio: 0.0,
  };

  private positions = [
    { x: 120, y: 90 }, { x: 260, y: 90 }, { x: 400, y: 90 }, { x: 540, y: 90 },
    { x: 190, y: 200 }, { x: 330, y: 200 }, { x: 470, y: 200 }, { x: 610, y: 200 },
    { x: 120, y: 310 }, { x: 260, y: 310 }, { x: 400, y: 310 }, { x: 540, y: 310 }
  ];

  private edges = [
    [0, 1], [1, 2], [2, 3],
    [0, 4], [1, 4], [1, 5], [2, 5], [2, 6], [3, 6], [3, 7],
    [4, 5], [5, 6], [6, 7],
    [4, 8], [4, 9], [5, 9], [5, 10], [6, 10], [6, 11], [7, 11],
    [8, 9], [9, 10], [10, 11]
  ];

  private groupColors = [
    '#3b82f6', '#3b82f6', '#3b82f6', 
    '#10b981', '#10b981', '#10b981', 
    '#f59e0b', '#f59e0b', '#f59e0b', 
    '#8b5cf6', '#8b5cf6', '#8b5cf6'
  ];

  private lenses: Record<string, LensConfig> = {
    state: {
      labels: ['x', 'y', 'z', 'ẋ', 'ẏ', 'ż', 'φ', 'θ', 'ψ', 'p', 'q', 'r'],
      caption: '<b>State-space reading.</b> Each node is one of the twelve state variables — position, linear velocity, Euler angles, and body rates. Edges mark where one state\'s dynamics depend on another (e.g. φ feeds ẍ through gravity). This is the reading that carries real mathematical weight for a single vehicle.'
    },
    block: {
      labels: ['Pos. ref', 'Position ctrl', 'Velocity loop', 'Attitude ref', 'Attitude ctrl', 'Rate ctrl', 'Allocator', 'Rotor thrusts', 'Quadrotor plant', 'IMU + GPS', 'Estimator', 'Fault detector'],
      caption: '<b>Block-diagram reading.</b> Same twelve positions, now read as functional stages a signal passes through — from reference, through control layers, to the physical plant, sensed and fed back. Easiest for a reader to grasp at a glance; doesn\'t carry equations on its own.'
    },
    graph: {
      labels: ['n1', 'n2', 'n3', 'n4', 'n5', 'n6', 'n7', 'n8', 'n9', 'n10', 'n11', 'n12'],
      caption: '<b>Network reading.</b> Nodes are generic states, edges are weighted couplings (inertia, gravity, aerodynamics). Elegant for visualizing which states are strongly linked — but for one drone it doesn\'t add new mathematics beyond the state-space view. It earns its keep for multi-drone, distributed control.'
    }
  };

  constructor() {
    this.initTheme();
    this.initMobileNav();
    this.initScrollSpy();
    this.initHexDiagram();
    this.initSimulator();
    this.initChecklist();
    this.initBackToTop();
  }

  /* ------------------------------------------------------------------------
   * Theme Controller
   * ------------------------------------------------------------------------ */
  private initTheme(): void {
    const toggleBtn = document.getElementById('themeToggle');
    if (!toggleBtn) return;

    toggleBtn.addEventListener('click', () => {
      this.currentTheme = this.currentTheme === 'dark' ? 'light' : 'dark';
      document.documentElement.setAttribute('data-theme', this.currentTheme);
      const icon = toggleBtn.querySelector('.theme-icon');
      const label = toggleBtn.querySelector('.theme-label');
      if (icon && label) {
        icon.textContent = this.currentTheme === 'dark' ? '🌙' : '☀️';
        label.textContent = this.currentTheme === 'dark' ? 'Dark Mode' : 'Light Mode';
      }
      this.renderSimulator();
    });
  }

  /* ------------------------------------------------------------------------
   * Mobile Drawer Navigation
   * ------------------------------------------------------------------------ */
  private initMobileNav(): void {
    const toggle = document.getElementById('mobileToggle');
    const sidebar = document.getElementById('tocNav');
    if (!toggle || !sidebar) return;

    toggle.addEventListener('click', () => {
      sidebar.classList.toggle('open');
      toggle.textContent = sidebar.classList.contains('open') ? '✕' : '☰';
    });

    sidebar.querySelectorAll('a').forEach(a => {
      a.addEventListener('click', () => {
        sidebar.classList.remove('open');
        toggle.textContent = '☰';
      });
    });
  }

  /* ------------------------------------------------------------------------
   * Scroll Spy using IntersectionObserver
   * ------------------------------------------------------------------------ */
  private initScrollSpy(): void {
    const links = Array.from(document.querySelectorAll<HTMLAnchorElement>('nav.toc-sidebar a.toc-link'));
    const sections = links
      .map(link => {
        const targetId = link.getAttribute('href')?.substring(1);
        return targetId ? document.getElementById(targetId) : null;
      })
      .filter((sec): sec is HTMLElement => sec !== null);

    const observerOptions = {
      root: null,
      rootMargin: '-20% 0px -60% 0px',
      threshold: 0
    };

    const observer = new IntersectionObserver((entries) => {
      entries.forEach(entry => {
        if (entry.isIntersecting) {
          const id = entry.target.id;
          links.forEach(link => {
            if (link.getAttribute('href') === `#${id}`) {
              link.classList.add('active');
            } else {
              link.classList.remove('active');
            }
          });
        }
      });
    }, observerOptions);

    sections.forEach(sec => observer.observe(sec));
  }

  /* ------------------------------------------------------------------------
   * Interactive Hex SVG Diagram Renderer
   * ------------------------------------------------------------------------ */
  private initHexDiagram(): void {
    const svg = document.getElementById('hexNet') as unknown as SVGElement;
    if (!svg) return;

    const ns = 'http://www.w3.org/2000/svg';
    svg.innerHTML = '';

    // Render Edges
    this.edges.forEach(e => {
      const a = this.positions[e[0]];
      const b = this.positions[e[1]];
      const line = document.createElementNS(ns, 'line');
      line.setAttribute('x1', a.x.toString());
      line.setAttribute('y1', a.y.toString());
      line.setAttribute('x2', b.x.toString());
      line.setAttribute('y2', b.y.toString());
      line.setAttribute('stroke', 'rgba(148, 163, 184, 0.4)');
      line.setAttribute('stroke-width', '1.5');
      svg.appendChild(line);
    });

    // Reference Feedback Arrows
    const inLine = document.createElementNS(ns, 'line');
    inLine.setAttribute('x1', '10'); inLine.setAttribute('y1', '90');
    inLine.setAttribute('x2', '100'); inLine.setAttribute('y2', '90');
    inLine.setAttribute('stroke', '#3b82f6'); inLine.setAttribute('stroke-width', '2');
    inLine.setAttribute('marker-end', 'url(#arrow)');
    svg.appendChild(inLine);

    const outLine = document.createElementNS(ns, 'line');
    outLine.setAttribute('x1', '560'); outLine.setAttribute('y1', '90');
    outLine.setAttribute('x2', '760'); outLine.setAttribute('y2', '90');
    outLine.setAttribute('stroke', '#3b82f6'); outLine.setAttribute('stroke-width', '2');
    outLine.setAttribute('marker-end', 'url(#arrow)');
    svg.appendChild(outLine);

    const fbLine = document.createElementNS(ns, 'polyline');
    fbLine.setAttribute('points', '740,90 740,355 10,355 10,100');
    fbLine.setAttribute('fill', 'none');
    fbLine.setAttribute('stroke', '#06b6d4');
    fbLine.setAttribute('stroke-width', '1.5');
    fbLine.setAttribute('stroke-dasharray', '4 4');
    fbLine.setAttribute('marker-end', 'url(#arrow)');
    svg.appendChild(fbLine);

    const defs = document.createElementNS(ns, 'defs');
    defs.innerHTML = '<marker id="arrow" viewBox="0 0 10 10" refX="8" refY="5" markerWidth="6" markerHeight="6" orient="auto-start-reverse"><path d="M0,0 L10,5 L0,10 z" fill="#3b82f6"/></marker>';
    svg.insertBefore(defs, svg.firstChild);

    // Summing Junction
    const sumCircle = document.createElementNS(ns, 'circle');
    sumCircle.setAttribute('cx', '100'); sumCircle.setAttribute('cy', '90'); sumCircle.setAttribute('r', '13');
    sumCircle.setAttribute('fill', 'var(--bg-card)'); sumCircle.setAttribute('stroke', '#3b82f6'); sumCircle.setAttribute('stroke-width', '2');
    svg.appendChild(sumCircle);

    ['M88,78 L112,102', 'M88,102 L112,78'].forEach(d => {
      const p = document.createElementNS(ns, 'path');
      p.setAttribute('d', d); p.setAttribute('stroke', '#3b82f6'); p.setAttribute('stroke-width', '1.5');
      svg.appendChild(p);
    });

    // Nodes
    this.positions.forEach((p, i) => {
      const g = document.createElementNS(ns, 'g');
      g.classList.add('node-group');
      g.setAttribute('data-index', i.toString());

      const c = document.createElementNS(ns, 'circle');
      c.setAttribute('cx', p.x.toString()); c.setAttribute('cy', p.y.toString()); c.setAttribute('r', '24');
      c.setAttribute('fill', 'var(--bg-card)'); c.setAttribute('stroke', this.groupColors[i]); c.setAttribute('stroke-width', '2.5');

      const t = document.createElementNS(ns, 'text');
      t.setAttribute('x', p.x.toString()); t.setAttribute('y', (p.y + 4).toString());
      t.setAttribute('text-anchor', 'middle');
      t.setAttribute('font-family', 'IBM Plex Mono, monospace');
      t.setAttribute('font-size', i === 0 ? '11' : '10');
      t.setAttribute('fill', 'var(--text-main)');
      t.classList.add('nodeLabel');

      g.appendChild(c);
      g.appendChild(t);
      svg.appendChild(g);
    });

    // Lens Tabs Listeners
    document.querySelectorAll('.lens-tab-btn').forEach(btn => {
      btn.addEventListener('click', (e) => {
        const target = e.currentTarget as HTMLButtonElement;
        const lensKey = target.getAttribute('data-lens') as 'state' | 'block' | 'graph';
        this.setLens(lensKey);
      });
    });

    this.setLens('state');
  }

  private setLens(key: 'state' | 'block' | 'graph'): void {
    this.currentLens = key;
    const lens = this.lenses[key];
    const labels = document.querySelectorAll('.nodeLabel');
    labels.forEach((lbl, i) => {
      lbl.textContent = lens.labels[i] || '';
    });

    const captionEl = document.getElementById('lensCaption');
    if (captionEl) {
      captionEl.innerHTML = lens.caption;
    }

    document.querySelectorAll('.lens-tab-btn').forEach(btn => {
      btn.classList.toggle('active', btn.getAttribute('data-lens') === key);
    });
  }

  /* ------------------------------------------------------------------------
   * FOPID Real-time Step Response Flight Simulator Engine
   * ------------------------------------------------------------------------ */
  private initSimulator(): void {
    const kpInput = document.getElementById('simKp') as HTMLInputElement;
    const kiInput = document.getElementById('simKi') as HTMLInputElement;
    const kdInput = document.getElementById('simKd') as HTMLInputElement;
    const alphaInput = document.getElementById('simAlpha') as HTMLInputElement;
    const faultInput = document.getElementById('simFault') as HTMLInputElement;

    if (!kpInput || !kiInput || !kdInput || !alphaInput || !faultInput) return;

    const updateSim = () => {
      this.simConfig.kp = parseFloat(kpInput.value);
      this.simConfig.ki = parseFloat(kiInput.value);
      this.simConfig.kd = parseFloat(kdInput.value);
      this.simConfig.alpha = parseFloat(alphaInput.value);
      this.simConfig.faultRatio = parseFloat(faultInput.value);

      document.getElementById('valKp')!.textContent = this.simConfig.kp.toFixed(1);
      document.getElementById('valKi')!.textContent = this.simConfig.ki.toFixed(1);
      document.getElementById('valKd')!.textContent = this.simConfig.kd.toFixed(1);
      document.getElementById('valAlpha')!.textContent = this.simConfig.alpha.toFixed(2);
      document.getElementById('valFault')!.textContent = `${Math.round(this.simConfig.faultRatio * 100)}%`;

      this.renderSimulator();
    };

    [kpInput, kiInput, kdInput, alphaInput, faultInput].forEach(inp => {
      inp.addEventListener('input', updateSim);
    });

    this.renderSimulator();
  }

  private renderSimulator(): void {
    const canvas = document.getElementById('simCanvas') as HTMLCanvasElement;
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    // Adjust for high-DPI displays
    const rect = canvas.getBoundingClientRect();
    canvas.width = rect.width * window.devicePixelRatio;
    canvas.height = rect.height * window.devicePixelRatio;
    ctx.scale(window.devicePixelRatio, window.devicePixelRatio);

    const width = rect.width;
    const height = rect.height;

    // Clear Canvas
    ctx.clearRect(0, 0, width, height);

    // Draw Grid Lines
    ctx.strokeStyle = this.currentTheme === 'dark' ? 'rgba(255,255,255,0.05)' : 'rgba(0,0,0,0.05)';
    ctx.lineWidth = 1;
    for (let x = 0; x < width; x += 40) {
      ctx.beginPath();
      ctx.moveTo(x, 0);
      ctx.lineTo(x, height);
      ctx.stroke();
    }
    for (let y = 0; y < height; y += 40) {
      ctx.beginPath();
      ctx.moveTo(0, y);
      ctx.lineTo(width, y);
      ctx.stroke();
    }

    // Step Reference Target Line (y = 1.0)
    const targetY = height * 0.35;
    ctx.strokeStyle = '#64748b';
    ctx.setLineDash([5, 5]);
    ctx.beginPath();
    ctx.moveTo(40, targetY);
    ctx.lineTo(width - 20, targetY);
    ctx.stroke();
    ctx.setLineDash([]);

    ctx.fillStyle = '#64748b';
    ctx.font = '11px IBM Plex Mono, monospace';
    ctx.fillText('Step Ref (1.0)', width - 110, targetY - 6);

    // Simulate Step Response Curves:
    // 1. Classical PID
    // 2. FOPID (Fractional)
    // 3. Fault-Tolerant Coupled FOPID

    const N = 200;
    const dt = 0.05;
    const baselineY = height * 0.85;

    const runSim = (isFOPID: boolean, isMIMO: boolean) => {
      let state = 0;
      let vel = 0;
      let integral = 0;
      let prevError = 0;
      const points: { x: number; y: number }[] = [];

      for (let i = 0; i < N; i++) {
        const error = 1.0 - state;
        integral += error * dt * (isFOPID ? Math.pow(dt, this.simConfig.alpha - 1) : 1);
        const derivative = (error - prevError) / dt;
        prevError = error;

        // Controller Output
        let u = this.simConfig.kp * error + this.simConfig.ki * integral + this.simConfig.kd * derivative;

        // Actuator Fault Loss
        const effectiveThrust = 1.0 - (isMIMO ? this.simConfig.faultRatio * 0.3 : this.simConfig.faultRatio);
        u *= effectiveThrust;

        // Plant Physics (Quadrotor 2nd Order System)
        const accel = u - 1.2 * vel;
        vel += accel * dt;
        state += vel * dt;

        const px = 40 + (i / N) * (width - 60);
        const py = baselineY - state * (baselineY - targetY);
        points.push({ x: px, y: Math.max(10, Math.min(height - 10, py)) });
      }
      return points;
    };

    const pidPoints = runSim(false, false);
    const fopidPoints = runSim(true, false);
    const mimoPoints = runSim(true, true);

    // Render Classical PID Line (Red/Rose)
    this.drawCurve(ctx, pidPoints, '#f43f5e', 2);
    // Render SISO FOPID Line (Amber)
    this.drawCurve(ctx, fopidPoints, '#f59e0b', 2);
    // Render Coupled MIMO FOPID Line (Emerald/Cyan)
    this.drawCurve(ctx, mimoPoints, '#10b981', 3);

    // Legend Overlay
    ctx.fillStyle = '#f43f5e';
    ctx.fillRect(50, 20, 12, 12);
    ctx.fillStyle = this.currentTheme === 'dark' ? '#f8fafc' : '#0f172a';
    ctx.fillText('Classical PID', 70, 30);

    ctx.fillStyle = '#f59e0b';
    ctx.fillRect(170, 20, 12, 12);
    ctx.fillText('SISO FOPID', 190, 30);

    ctx.fillStyle = '#10b981';
    ctx.fillRect(270, 20, 12, 12);
    ctx.fillText('Coupled MIMO FOPID (Proposed)', 290, 30);
  }

  private drawCurve(ctx: CanvasRenderingContext2D, points: { x: number; y: number }[], color: string, width: number): void {
    if (points.length === 0) return;
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.beginPath();
    ctx.moveTo(points[0].x, points[0].y);
    for (let i = 1; i < points.length; i++) {
      ctx.lineTo(points[i].x, points[i].y);
    }
    ctx.stroke();
  }

  /* ------------------------------------------------------------------------
   * Interactive Submission Checklist Component
   * ------------------------------------------------------------------------ */
  private initChecklist(): void {
    const items = document.querySelectorAll<HTMLLabelElement>('.checklist-item');
    const progressBar = document.getElementById('checklistBar');
    if (!items.length || !progressBar) return;

    const updateProgress = () => {
      let checkedCount = 0;
      items.forEach(item => {
        const checkbox = item.querySelector<HTMLInputElement>('.checklist-checkbox');
        if (checkbox && checkbox.checked) {
          checkedCount++;
          item.classList.add('checked');
        } else {
          item.classList.remove('checked');
        }
      });
      const pct = (checkedCount / items.length) * 100;
      progressBar.style.width = `${pct}%`;
      const counter = document.getElementById('checklistCounter');
      if (counter) {
        counter.textContent = `${checkedCount} of ${items.length} tasks completed`;
      }
    };

    items.forEach(item => {
      const checkbox = item.querySelector<HTMLInputElement>('.checklist-checkbox');
      if (checkbox) {
        checkbox.addEventListener('change', updateProgress);
      }
    });

    updateProgress();
  }

  /* ------------------------------------------------------------------------
   * Back to Top Smooth Scroll Button
   * ------------------------------------------------------------------------ */
  private initBackToTop(): void {
    const btn = document.getElementById('backToTop');
    if (!btn) return;

    window.addEventListener('scroll', () => {
      if (window.scrollY > 400) {
        btn.classList.add('visible');
      } else {
        btn.classList.remove('visible');
      }
    });

    btn.addEventListener('click', () => {
      window.scrollTo({ top: 0, behavior: 'smooth' });
    });
  }
}

// Instantiate App when DOM Ready
document.addEventListener('DOMContentLoaded', () => {
  new AppController();
});
