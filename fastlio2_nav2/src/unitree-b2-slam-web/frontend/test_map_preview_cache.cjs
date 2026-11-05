const assert=require('node:assert/strict'),fs=require('node:fs'),ts=require('typescript');
const cache={};new Function('exports',ts.transpileModule(fs.readFileSync('src/services/mapPreviewCache.ts','utf8'),{compilerOptions:{module:ts.ModuleKind.CommonJS}}).outputText)(cache);
const cloud=n=>({points:Array(n).fill({x:0,y:0,z:0}),count:n});
for(let i=0;i<8;i++)cache.setCachedPreview('m'+i,cloud(200000),1);
assert.equal(cache.getCachedPreview('m0',1),null);
assert.notEqual(cache.getCachedPreview('m5',1),null);
cache.setCachedPreview('new',cloud(200000),1);
assert.equal(cache.getCachedPreview('m6',1),null); // m5 was touched, m6 is oldest.
assert.notEqual(cache.getCachedPreview('m5',1),null);
cache.setCachedPreview('large',cloud(600001),1);
assert.equal(cache.getCachedPreview('large',1),null);
assert.equal(cache.getCachedPreview('m5',2),null); // stale version invalidates.
cache.clearAllCachedPreviews();
for(let i=0;i<6;i++)cache.setCachedPreview('small'+i,cloud(1),1);
assert.equal(cache.getCachedPreview('small0',1),null); // entry count cap also applies.
cache.clearCachedPreview('small5');assert.equal(cache.getCachedPreview('small5',1),null);
cache.clearAllCachedPreviews();cache.setCachedPreview('replace',cloud(400000),1);cache.setCachedPreview('replace',cloud(200000),2);cache.setCachedPreview('other',cloud(400000),1);
assert.notEqual(cache.getCachedPreview('replace',2),null); // replace did not double count.
console.log('map preview cache: point budget, entry cap, LRU, versions, replacement and clear: PASS');
