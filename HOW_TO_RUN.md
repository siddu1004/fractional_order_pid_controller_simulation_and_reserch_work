# How to Run the Quadrotor FOPID Simulation & Web Dashboard

This guide provides step-by-step instructions for running the numerical simulation engine, launching the web dashboard, and interacting with the REST API.

---

## 📋 Prerequisites

- **Python**: Version 3.10 or higher (no external third-party libraries required; uses standard Python standard library).
- **Node.js** *(Optional)*: Version 18 or higher (if you choose to run the Node.js server instead of Python server).

---

## 🐍 1. Running the Python Simulation Suite

To execute the complete 12-prompt simulation suite (covering non-linear dynamics, hover linearization, Oustaloup filtering, SISO FOPID, control allocation, Matignon stability check, RK4 numerical integration, fault scenarios, and parameter optimization):

```bash
python run_simulation.py
```

### Output:
- Interactive console log detailing the step-by-step execution of Prompts 1 through 12.
- Saves verified JSON benchmark results to `simulation_results.json`.

---

## 🌐 2. Launching the Web Server & Interactive Dashboard

You can run the web server using either **Python** or **Node.js**.

### Option A: Python Multithreaded Server (Recommended)
```bash
python server.py
```

### Option B: Node.js Server
```bash
node server.js
```

Once launched, open your web browser and navigate to:
```
http://localhost:3000
```

---

## ⚡ 3. Using the REST API Endpoints

When `server.py` or `server.js` is running, the following API endpoints are available:

### 1. Fetch Latest Benchmark Results (`/api/results`)
Returns the latest simulation results in JSON format.

```bash
# Using cURL
curl http://localhost:3000/api/results
```

```python
# Using Python
import urllib.request, json
with urllib.request.urlopen("http://localhost:3000/api/results") as response:
    data = json.loads(response.read().decode())
    print(data)
```

### 2. Trigger Live Simulation Run (`/api/simulate`)
Executes `run_simulation.py` in the background and returns updated benchmark data.

```bash
# Using cURL
curl http://localhost:3000/api/simulate
```

---

## 🛩️ 4. Interactive Web Flight Simulator

In the web interface at `http://localhost:3000`:
1. Scroll down to **Section 07: Fault Tolerance & Interactive Simulator**.
2. Adjust gains ($K_p, K_i, K_d$), fractional order ($\alpha$), or rotor health factor ($\gamma$).
3. Click scenario presets:
   - **⚡ Nominal Hover**: Healthy quadrotor hover.
   - **⚠️ 30% Degradation**: Rotor 1 loses 30% thrust.
   - **🚨 50% Motor Fault**: Rotor 1 experiences 50% fault at $t=30\text{ s}$.
4. Click **`▶️ Run Live 12-Prompt Benchmark Simulation`** to trigger live backend execution and update the live dashboard cards.
