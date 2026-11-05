const assert=require('node:assert/strict');const ts=require('typescript');const fs=require('node:fs');
const exportsObject={};new Function('exports',ts.transpileModule(fs.readFileSync('src/utils/navigationWorkflow.ts','utf8'),{compilerOptions:{module:ts.ModuleKind.CommonJS}}).outputText)(exportsObject);
const f=exportsObject.navigationBlockReason;const ok={mapSelected:true,nodesRunning:true,localized:true,outputEnabled:true,taskActive:false};
assert.equal(f(ok),null);
for(const change of [{mapSelected:false},{nodesRunning:false},{localized:false},{outputEnabled:null},{outputEnabled:false},{taskActive:true}])assert.equal(typeof f({...ok,...change}),'string');
console.log('navigation workflow: 7 scenarios passed');
