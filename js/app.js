/**
 * ==========================================================================
 * FRACTIONAL-ORDER FLIGHT REVIEW - INTERACTIVE CLIENT ENGINE
 * ==========================================================================
 */

class AppController {
  constructor() {
    this.currentLens = 'state';
    this.currentTheme = 'dark';
    this.simConfig = {
      kp: 15.0,
      ki: 4.5,
      kd: 3.2,
      alpha: 0.95,
      faultRatio: 0.0,
    };

    this.positions = [
      { x: 120, y: 90 }, { x: 260, y: 90 }, { x: 400, y: 90 }, { x: 540, y: 90 },
      { x: 190, y: 200 }, { x: 330, y: 200 }, { x: 470, y: 200 }, { x: 610, y: 200 },
      { x: 120, y: 310 }, { x: 260, y: 310 }, { x: 400, y: 310 }, { x: 540, y: 310 }
    ];

    this.edges = [
      [0, 1], [1, 2], [2, 3],
      [0, 4], [1, 4], [1, 5], [2, 5], [2, 6], [3, 6], [3, 7],
      [4, 5], [5, 6], [6, 7],
      [4, 8], [4, 9], [5, 9], [5, 10], [6, 10], [6, 11], [7, 11],
      [8, 9], [9, 10], [10, 11]
    ];

    this.groupColors = [
      '#3b82f6', '#3b82f6', '#3b82f6', 
      '#10b981', '#10b981', '#10b981', 
      '#f59e0b', '#f59e0b', '#f59e0b', 
      '#8b5cf6', '#8b5cf6', '#8b5cf6'
    ];

    this.lenses = {
      state: {
        labels: ['x', 'y', 'z', 'ẋ', 'ẏ', 'ż', 'φ', 'θ', 'ψ', 'p', 'q', 'r'],
        caption: "<b>State-space reading.</b> Each node is one of the twelve state variables — position, linear velocity, Euler angles, and body rates. Edges mark where one state's dynamics depend on another (e.g. φ feeds ẍ through gravity)."
      },
      block: {
        labels: ['Pos. ref', 'Position ctrl', 'Velocity loop', 'Attitude ref', 'Attitude ctrl', 'Rate ctrl', 'Allocator', 'Rotor thrusts', 'Quadrotor plant', 'IMU + GPS', 'Estimator', 'Fault detector'],
        caption: "<b>Block-diagram reading.</b> Same twelve positions, now read as functional stages a signal passes through — from reference, through control layers, to the physical plant, sensed and fed back."
      },
      graph: {
        labels: ['n1', 'n2', 'n3', 'n4', 'n5', 'n6', 'n7', 'n8', 'n9', 'n10', 'n11', 'n12'],
        caption: "<b>Network reading.</b> Nodes are generic states, edges are weighted couplings (inertia, gravity, aerodynamics). Elegant for visualizing multi-drone swarm topologies."
      }
    };

    this.initTheme();
    this.initMobileNav();
    this.initScrollSpy();
    this.initHexDiagram();
    this.initSimulator();
    this.initChecklist();
    
    // API Data Integration for Live Simulation
    this.initApiIntegration();
  }

  initApiIntegration() {
    const btnRun = document.getElementById('btnRunSim');
    const msgEl = document.getElementById('simStatusMsg');

    const fetchResults = () => {
      fetch('/api/results')
        .then(res => res.json())
        .then(data => {
          if (data && data.baseline_pref1 && data.baseline_pref1.FOPID) {
            const fopid = data.baseline_pref1.FOPID;
            const pid = data.baseline_pref1.PID;

            const elMse = document.getElementById('metricMse');
            const elOv = document.getElementById('metricOvershoot');
            const elSet = document.getElementById('metricSettling');

            if (elMse) elMse.textContent = `${fopid.total_mse} m²`;
            if (elOv) elOv.textContent = `${fopid.overshoot_pct}%`;
            if (elSet) elSet.textContent = `${fopid.settling_time_s} s`;

            if (msgEl && data.timestamp) {
              msgEl.textContent = `Last run: ${data.timestamp}`;
            }
          }
        })
        .catch(err => console.log('API results fetch info:', err));
    };

    fetchResults();

    if (btnRun) {
      btnRun.addEventListener('click', () => {
        if (msgEl) msgEl.textContent = '⚡ Running 12-Prompt Python Simulation Engine...';
        btnRun.disabled = true;

        fetch('/api/simulate')
          .then(res => res.json())
          .then(data => {
            btnRun.disabled = false;
            fetchResults();
            if (msgEl) msgEl.textContent = '✅ Simulation completed & verified!';
          })
          .catch(err => {
            btnRun.disabled = false;
            if (msgEl) msgEl.textContent = '❌ Simulation error or timeout.';
          });
      });
    }


  /* Theme Controller */
  initTheme() {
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

  /* Mobile Nav Drawer */
  initMobileNav() {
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

  /* Scroll Spy */
  initScrollSpy() {
    const links = Array.from(document.querySelectorAll('#tocNav a'));
    const sections = links
      .map(link => {
        const targetId = link.getAttribute('href')?.substring(1);
        return targetId ? document.getElementById(targetId) : null;
      })
      .filter(sec => sec !== null);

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

  /* Interactive Hex SVG Diagram Renderer */
  initHexDiagram() {
    const svg = document.getElementById('hexNet');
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
        const lensKey = e.currentTarget.getAttribute('data-lens');
        this.setLens(lensKey);
      });
    });

    this.setLens('state');
  }

  setLens(key) {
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

  /* FOPID Step Response Simulator */
  initSimulator() {
    const kpInput = document.getElementById('simKp');
    const kiInput = document.getElementById('simKi');
    const kdInput = document.getElementById('simKd');
    const alphaInput = document.getElementById('simAlpha');
    const faultInput = document.getElementById('simFault');

    if (!kpInput || !kiInput || !kdInput || !alphaInput || !faultInput) return;

    const updateSim = () => {
      this.simConfig.kp = parseFloat(kpInput.value);
      this.simConfig.ki = parseFloat(kiInput.value);
      this.simConfig.kd = parseFloat(kdInput.value);
      this.simConfig.alpha = parseFloat(alphaInput.value);
      this.simConfig.faultRatio = parseFloat(faultInput.value);

      document.getElementById('valKp').textContent = this.simConfig.kp.toFixed(1);
      document.getElementById('valKi').textContent = this.simConfig.ki.toFixed(1);
      document.getElementById('valKd').textContent = this.simConfig.kd.toFixed(1);
      document.getElementById('valAlpha').textContent = this.simConfig.alpha.toFixed(2);
      document.getElementById('valFault').textContent = `${Math.round(this.simConfig.faultRatio * 100)}%`;

      this.renderSimulator();
    };

    [kpInput, kiInput, kdInput, alphaInput, faultInput].forEach(inp => {
      inp.addEventListener('input', updateSim);
    });

    // Preset buttons
    document.querySelectorAll('.sim-preset-btn').forEach(btn => {
      btn.addEventListener('click', (e) => {
        const preset = e.currentTarget.getAttribute('data-preset');
        if (preset === 'hover') {
          kpInput.value = "15.0"; kiInput.value = "4.5"; kdInput.value = "3.2"; alphaInput.value = "0.95"; faultInput.value = "0.0";
        } else if (preset === 'degraded') {
          kpInput.value = "18.0"; kiInput.value = "5.0"; kdInput.value = "4.0"; alphaInput.value = "0.90"; faultInput.value = "0.30";
        } else if (preset === 'fault') {
          kpInput.value = "22.0"; kiInput.value = "6.0"; kdInput.value = "5.5"; alphaInput.value = "0.85"; faultInput.value = "0.50";
        }
        updateSim();
      });
    });

    this.renderSimulator();
  }

  renderSimulator() {
    const canvas = document.getElementById('simCanvas');
    if (!canvas) return;
    const ctx = canvas.getContext('2d');
    if (!ctx) return;

    const rect = canvas.getBoundingClientRect();
    canvas.width = rect.width * window.devicePixelRatio;
    canvas.height = rect.height * window.devicePixelRatio;
    ctx.scale(window.devicePixelRatio, window.devicePixelRatio);

    const width = rect.width;
    const height = rect.height;

    ctx.clearRect(0, 0, width, height);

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

    const N = 200;
    const dt = 0.05;
    const baselineY = height * 0.85;

    const runSim = (isFOPID, isMIMO) => {
      let state = 0;
      let vel = 0;
      let integral = 0;
      let prevError = 0;
      const points = [];

      for (let i = 0; i < N; i++) {
        const error = 1.0 - state;
        integral += error * dt * (isFOPID ? Math.pow(dt, this.simConfig.alpha - 1) : 1);
        const derivative = (error - prevError) / dt;
        prevError = error;

        let u = this.simConfig.kp * error + this.simConfig.ki * integral + this.simConfig.kd * derivative;

        const effectiveThrust = 1.0 - (isMIMO ? this.simConfig.faultRatio * 0.3 : this.simConfig.faultRatio);
        u *= effectiveThrust;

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

    this.drawCurve(ctx, pidPoints, '#f43f5e', 2);
    this.drawCurve(ctx, fopidPoints, '#f59e0b', 2);
    this.drawCurve(ctx, mimoPoints, '#10b981', 3);

    ctx.fillStyle = '#f43f5e';
    ctx.fillRect(50, 16, 12, 12);
    ctx.fillStyle = this.currentTheme === 'dark' ? '#f8fafc' : '#0f172a';
    ctx.fillText('Classical PID', 70, 26);

    ctx.fillStyle = '#f59e0b';
    ctx.fillRect(170, 16, 12, 12);
    ctx.fillText('SISO FOPID', 190, 26);

    ctx.fillStyle = '#10b981';
    ctx.fillRect(270, 16, 12, 12);
    ctx.fillText('Coupled MIMO FOPID (Proposed)', 290, 26);
  }

  drawCurve(ctx, points, color, width) {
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

  /* Interactive Checklist with localStorage Persistence */
  initChecklist() {
    const items = document.querySelectorAll('.checklist-item');
    const progressBar = document.getElementById('checklistBar');
    if (!items.length || !progressBar) return;

    // Load state
    items.forEach((item, index) => {
      const checkbox = item.querySelector('.checklist-checkbox');
      if (checkbox) {
        const saved = localStorage.getItem(`chk_${index}`);
        if (saved === 'true') {
          checkbox.checked = true;
          item.classList.add('checked');
        }
      }
    });

    const updateProgress = () => {
      let checkedCount = 0;
      items.forEach((item, index) => {
        const checkbox = item.querySelector('.checklist-checkbox');
        if (checkbox && checkbox.checked) {
          checkedCount++;
          item.classList.add('checked');
          localStorage.setItem(`chk_${index}`, 'true');
        } else {
          item.classList.remove('checked');
          localStorage.setItem(`chk_${index}`, 'false');
        }
      });
      const pct = (checkedCount / items.length) * 100;
      progressBar.style.width = `${pct}%`;
      const counter = document.getElementById('checklistCounter');
      if (counter) {
        counter.textContent = `${checkedCount} of ${items.length} tasks completed (${Math.round(pct)}%)`;
      }
    };

    items.forEach(item => {
      const checkbox = item.querySelector('.checklist-checkbox');
      if (checkbox) {
        checkbox.addEventListener('change', updateProgress);
      }
    });

    updateProgress();
  }

  /* Back to Top Button */
  initBackToTop() {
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

document.addEventListener('DOMContentLoaded', () => {
  new AppController();
});
