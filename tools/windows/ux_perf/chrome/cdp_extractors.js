/*
 * RasPutWin Chrome UX/Perf CDP Browser-Side Probes & Benchmark Extractors
 * Pure ES6 IIFE expressions evaluated via CDP Runtime.evaluate (returnByValue: true).
 */

var RasPutWinCdpExpressions = {
  webglProbe: "(() => {\n" +
    "  const info = {\n" +
    "    ok: false,\n" +
    "    renderer: '',\n" +
    "    vendor: '',\n" +
    "    glVersion: '',\n" +
    "    innerWidth: Number(window.innerWidth || 0),\n" +
    "    innerHeight: Number(window.innerHeight || 0),\n" +
    "    screenWidth: Number(window.screen ? window.screen.width : 0),\n" +
    "    screenHeight: Number(window.screen ? window.screen.height : 0),\n" +
    "    dpr: Number(window.devicePixelRatio || 1),\n" +
    "    userAgent: String(navigator.userAgent || '')\n" +
    "  };\n" +
    "  const canvas = document.createElement('canvas');\n" +
    "  const gl = canvas.getContext('webgl2') || canvas.getContext('webgl') || canvas.getContext('experimental-webgl');\n" +
    "  if (!gl) {\n" +
    "    info.error = 'WebGL context unavailable';\n" +
    "    return info;\n" +
    "  }\n" +
    "  const dbg = gl.getExtension('WEBGL_debug_renderer_info');\n" +
    "  info.ok = true;\n" +
    "  info.renderer = String(dbg ? gl.getParameter(dbg.UNMASKED_RENDERER_WEBGL) : gl.getParameter(gl.RENDERER));\n" +
    "  info.vendor = String(dbg ? gl.getParameter(dbg.UNMASKED_VENDOR_WEBGL) : gl.getParameter(gl.VENDOR));\n" +
    "  info.glVersion = String(gl.getParameter(gl.VERSION) || '');\n" +
    "  return info;\n" +
    "})()",

  motionMarkReady: "(() => {\n" +
    "  const btn = document.getElementById('start-button');\n" +
    "  const ctrlOk = typeof window.benchmarkController === 'object' && window.benchmarkController !== null &&\n" +
    "                 typeof window.benchmarkController.startBenchmark === 'function';\n" +
    "  const label = document.getElementById('frame-rate-label');\n" +
    "  return {\n" +
    "    readyState: String(document.readyState || ''),\n" +
    "    controllerReady: ctrlOk,\n" +
    "    buttonReady: Boolean(btn && !btn.disabled),\n" +
    "    frameRateText: label ? String(label.textContent || '').trim() : ''\n" +
    "  };\n" +
    "})()",

  motionMarkStart: "(() => {\n" +
    "  if (!window.benchmarkController || typeof window.benchmarkController.startBenchmark !== 'function') {\n" +
    "    return { started: false, error: 'benchmarkController.startBenchmark missing' };\n" +
    "  }\n" +
    "  window.benchmarkController.startBenchmark();\n" +
    "  return { started: true };\n" +
    "})()",

  motionMarkPollAndExtract: "(() => {\n" +
    "  const required = ['Multiply', 'Canvas Arcs', 'Leaves', 'Paths', 'Canvas Lines', 'Images', 'Design', 'Suits'];\n" +
    "  const resultsSec = document.querySelector('section#results.selected');\n" +
    "  if (!resultsSec) {\n" +
    "    const frame = document.querySelector('#test-container iframe');\n" +
    "    return {\n" +
    "      done: false,\n" +
    "      activeFrame: frame ? String(frame.getAttribute('src') || '') : ''\n" +
    "    };\n" +
    "  }\n" +
    "  const round2 = (n) => Math.round(Number(n) * 100) / 100;\n" +
    "  let overall = null;\n" +
    "  const subtests = {};\n" +
    "  if (window.benchmarkRunnerClient && window.benchmarkRunnerClient.results) {\n" +
    "    const dash = window.benchmarkRunnerClient.results;\n" +
    "    if (typeof dash.score === 'number' && isFinite(dash.score)) {\n" +
    "      overall = round2(dash.score);\n" +
    "    }\n" +
    "    const iters = dash.results;\n" +
    "    if (Array.isArray(iters) && iters.length > 0 && iters[0]) {\n" +
    "      const testsObj = iters[0].testsResults || iters[0].tests || {};\n" +
    "      for (const suiteName of Object.keys(testsObj)) {\n" +
    "        const suite = testsObj[suiteName] || {};\n" +
    "        for (const testName of Object.keys(suite)) {\n" +
    "          const entry = suite[testName];\n" +
    "          if (entry && typeof entry.score === 'number' && isFinite(entry.score)) {\n" +
    "            subtests[testName] = round2(entry.score);\n" +
    "          }\n" +
    "        }\n" +
    "      }\n" +
    "    }\n" +
    "  }\n" +
    "  if (overall === null) {\n" +
    "    const scoreEl = document.querySelector('#results .score');\n" +
    "    if (scoreEl) {\n" +
    "      const parsed = parseFloat(String(scoreEl.textContent || '').trim());\n" +
    "      if (isFinite(parsed)) overall = round2(parsed);\n" +
    "    }\n" +
    "  }\n" +
    "  const nameCells = Array.from(document.querySelectorAll('#results-header tbody tr td:not(.suites-separator)'));\n" +
    "  const scoreCells = Array.from(document.querySelectorAll('#results-score tbody tr td:not(.suites-separator)'));\n" +
    "  for (let i = 0; i < Math.min(nameCells.length, scoreCells.length); i++) {\n" +
    "    const k = String(nameCells[i].textContent || '').trim();\n" +
    "    const v = parseFloat(String(scoreCells[i].textContent || '').trim());\n" +
    "    if (k && !(k in subtests) && isFinite(v)) {\n" +
    "      subtests[k] = round2(v);\n" +
    "    }\n" +
    "  }\n" +
    "  const ordered = {};\n" +
    "  const missing = [];\n" +
    "  for (const k of required) {\n" +
    "    if (typeof subtests[k] === 'number' && isFinite(subtests[k])) {\n" +
    "      ordered[k] = subtests[k];\n" +
    "    } else {\n" +
    "      missing.push(k);\n" +
    "    }\n" +
    "  }\n" +
    "  return {\n" +
    "    done: true,\n" +
    "    score: overall,\n" +
    "    subtests: ordered,\n" +
    "    missing: missing\n" +
    "  };\n" +
    "})()",

  speedometerReadyAndStart: "(() => {\n" +
    "  const btn = document.querySelector('.start-tests-button');\n" +
    "  const client = globalThis.benchmarkClient;\n" +
    "  if (document.readyState !== 'complete' || !btn || !client) {\n" +
    "    return { ready: false, started: false };\n" +
    "  }\n" +
    "  if (!client._isRunning && !client._hasResults) {\n" +
    "    btn.click();\n" +
    "  }\n" +
    "  return {\n" +
    "    ready: true,\n" +
    "    started: Boolean(client._isRunning || client._hasResults)\n" +
    "  };\n" +
    "})()",

  speedometerPollAndExtract: "(() => {\n" +
    "  const resEl = document.querySelector('#result-number');\n" +
    "  const resText = resEl ? String(resEl.textContent || '').trim() : '';\n" +
    "  const client = globalThis.benchmarkClient;\n" +
    "  const isRunning = client ? Boolean(client._isRunning) : false;\n" +
    "  if (!resText || isRunning) {\n" +
    "    const lbl = document.getElementById('info-label');\n" +
    "    const prog = document.getElementById('info-progress');\n" +
    "    return {\n" +
    "      done: false,\n" +
    "      suite: lbl ? String(lbl.textContent || '').trim() : '',\n" +
    "      progress: prog ? String(prog.textContent || '').trim() : ''\n" +
    "    };\n" +
    "  }\n" +
    "  const round2 = (n) => Math.round(Number(n) * 100) / 100;\n" +
    "  let score = parseFloat(resText);\n" +
    "  if (!isFinite(score) && client && client.metrics && client.metrics.Score && isFinite(client.metrics.Score.mean)) {\n" +
    "    score = client.metrics.Score.mean;\n" +
    "  }\n" +
    "  score = isFinite(score) ? round2(score) : null;\n" +
    "  const subtests = {};\n" +
    "  if (client && client.metrics) {\n" +
    "    const metricsList = Object.values(client.metrics);\n" +
    "    for (const m of metricsList) {\n" +
    "      if (m && !m.parent && Array.isArray(m.children) && m.children.length > 0 && typeof m.mean === 'number' && isFinite(m.mean)) {\n" +
    "        subtests[String(m.name)] = round2(m.mean);\n" +
    "      }\n" +
    "    }\n" +
    "  }\n" +
    "  if (Object.keys(subtests).length === 0 && client && Array.isArray(client._measuredValuesList) && client._measuredValuesList.length > 0) {\n" +
    "    const sums = {};\n" +
    "    const counts = {};\n" +
    "    for (const iter of client._measuredValuesList) {\n" +
    "      if (!iter || !iter.tests) continue;\n" +
    "      for (const sName of Object.keys(iter.tests)) {\n" +
    "        const total = iter.tests[sName] ? iter.tests[sName].total : NaN;\n" +
    "        if (typeof total === 'number' && isFinite(total)) {\n" +
    "          sums[sName] = (sums[sName] || 0) + total;\n" +
    "          counts[sName] = (counts[sName] || 0) + 1;\n" +
    "        }\n" +
    "      }\n" +
    "    }\n" +
    "    for (const sName of Object.keys(sums)) {\n" +
    "      subtests[sName] = round2(sums[sName] / counts[sName]);\n" +
    "    }\n" +
    "  }\n" +
    "  return {\n" +
    "    done: true,\n" +
    "    score: score,\n" +
    "    subtests: subtests\n" +
    "  };\n" +
    "})()"
};

if (typeof module !== 'undefined' && module.exports) {
  module.exports = RasPutWinCdpExpressions;
}
