// Offline smoke test for the generated data bindings. No network or browser required.
const fs=require("fs"),vm=require("vm"),assert=require("assert");
const script=fs.readFileSync("docs/phase7/index.html","utf8").split("<script>")[1].split("</script>")[0];
const elements={};
let rows=0,arcs=0;
const canvas={getContext(){return new Proxy({arc(){arcs++}},{get:(t,k)=>t[k]||(()=>{})})}};
const document={getElementById(id){return elements[id]??={value:id==="pair"?"1":"4",append(){},replaceChildren(){rows=0},insertRow(){if(id==="city")rows++;return {insertCell(){return {}}}}}},querySelectorAll(){return [canvas,canvas]},createElement(){return {}}};
vm.runInNewContext(script,{document});
assert(rows>1 && arcs===2);
elements.failures.onclick();
assert(rows===1);
elements.pair.value="2";
elements.pair.onchange();
elements.scrub.value="16";elements.scrub.oninput();
assert(elements.clock.textContent==="16.00 s" && arcs===6);
console.log("Replay, trial selector, time control and historical failure filter OK");
