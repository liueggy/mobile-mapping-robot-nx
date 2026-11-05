const assert = require('node:assert/strict');
const fs = require('node:fs');
const ts = require('typescript');
const Module = require('node:module');
const filename = require('node:path').resolve(__dirname, 'src/utils/runtimeStatus.ts');
const output = ts.transpileModule(fs.readFileSync(filename, 'utf8'), { compilerOptions: { module: ts.ModuleKind.CommonJS } });
const mod = new Module(filename); mod._compile(output.outputText, filename);
const {navigationSummary, statusIsStale} = mod.exports;
const base = {navigation_running: true, localization_locked: true, navigation_status: {state: 'launch_started', message: '等待重定位', active: false}};
assert.equal(navigationSummary(base).label, '定位已锁定，尚未发送目标');
assert.equal(navigationSummary({...base, navigation_running: false}).label, '导航节点未运行');
assert.equal(navigationSummary({...base, localization_locked: false}).label, '节点已启动，等待重定位');
assert.equal(navigationSummary({...base, navigation_status: {state:'failed',message:'失败'}}).severity, 'warning');
assert.equal(statusIsStale(100, null, 200), false);
assert.equal(statusIsStale(100, null, 10101), true);
assert.equal(statusIsStale(100, '网络错误', 200), true);
assert.equal(statusIsStale(null, null, 200), true);
for (const [state, severity] of [['succeeded','success'],['canceled','warning'],['failed','warning'],['moving','info'],['paused','info'],['unknown','info']]) {
  assert.equal(navigationSummary({...base,navigation_status:{state,active:false,message:state}}).severity,severity);
}
console.log('runtime status: 14 assertions passed');
