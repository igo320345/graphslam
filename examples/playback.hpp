#pragma once

// Embed the viewer so exported recordings work offline.
constexpr auto playback = R"HTML(<!doctype html>
<html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Graph SLAM · Scan replay</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;padding:24px;max-width:1280px;background:#f4f6f7;color:#172e3c;font:15px system-ui}
header,nav,footer,.row{display:flex;align-items:center;gap:12px;flex-wrap:wrap}
header,.row{justify-content:space-between}h1{font-size:26px;margin:0}h2{font-size:17px;margin:0}
main{display:grid;grid-template-columns:1.75fr 1fr;gap:16px;margin:18px 0}
section,footer{background:white;border:1px solid #dce3e6;border-radius:14px;padding:16px;min-width:0}
canvas{width:100%;display:block;border-radius:8px;margin:12px 0;background:#f6fafb}
button,select{font:inherit;border:1px solid #ced9dd;background:white;color:inherit;padding:8px 13px;border-radius:8px;cursor:pointer}
button:hover{background:#e5efef}button.active,#play{background:#124d50;color:white}
input{flex:1;min-width:100px;accent-color:#087a72}
small,#stats,#detail{font-variant-numeric:tabular-nums;color:#49616d;line-height:1.6}
#detail{white-space:pre-line}#phase{font-weight:650;color:#087268}#caption{margin:8px 0 0}
@media(max-width:760px){main{grid-template-columns:1fr}body{padding:10px}nav{margin-top:8px}}
[hidden]{display:none!important}
#matrices{margin:18px 0}
#plots{display:grid;grid-template-columns:repeat(4,minmax(0,1fr));gap:16px;margin:18px 0}
#plots canvas{cursor:crosshair;border:1px solid #dce3e6}
#plots small{display:block}
#matrices input{accent-color:#08776e}
#contribution{background:#edf5f5;padding:12px;border-radius:8px;line-height:1.6}
@media(max-width:960px){#plots{grid-template-columns:repeat(2,minmax(0,1fr))}}
@media(max-width:520px){#plots{grid-template-columns:1fr}}
</style>
<header><h1>Graph SLAM</h1><nav><button id="build">Build graph</button>
<button id="matrixMode" aria-pressed="false">Matrices</button><button id="opt">Next optimization</button><button id="end">Final map</button></nav></header>
<section id="matrices" hidden>
<div class="row"><h2>Graph and matrix sparsity</h2>
<label><input type="checkbox" id="anchor" checked> Fix pose 0</label>
<label><input type="checkbox" id="includeLoops" checked> Include loop closures</label>
<small id="matrixCount"></small></div>
<div id="plots">
<div><b>Pose graph</b><canvas id="network" width="900" height="900"></canvas><small>Teal · sequential &nbsp; Purple · loop</small></div>
<div><b>Adjacency A</b><canvas id="adj" width="900" height="900"></canvas><small id="adjSize"></small></div>
<div><b>Jacobian J</b><canvas id="jac" width="900" height="900"></canvas><small id="jacSize"></small></div>
<div><b>Hessian H = JᵀWJ</b><canvas id="hess" width="900" height="900"></canvas><small id="hessSize"></small></div>
</div>
<div class="row"><label for="edgeIndex">Selected edge</label><input id="edgeIndex" type="range" min="0" max="0" value="0">
<b id="edgeLabel" style="color:#b5480a"></b></div>
<p id="contribution"></p>
<small>Click a graph edge or matrix entry to trace it in orange. Rows run down, columns run right.
Each mark in J and H represents a structural 3 × 3 block. Dark diagonal blocks collect contributions from incident edges.
The toggles only affect this diagram. Use the replay controls below to change the graph.</small>
</section>
<main id="replay"><section><div class="row"><h2>Pose graph</h2><small style="color:#a52a85">Purple · loop closures</small><small id="stats"></small></div>
<canvas id="map" width="1000" height="700"></canvas>
<div id="phase"></div><p id="caption"></p></section>
<section><h2 id="title"></h2><canvas id="local" width="600" height="430"></canvas>
<label id="inspect" hidden>Pose <input id="pose" type="range" min="0" style="width:80%"></label>
<div id="detail"></div></section></main>
<footer><button id="back" aria-label="Previous step">←</button><button id="play">Play</button>
<button id="next" aria-label="Next step">→</button><input id="step" type="range" min="0" aria-label="Playback position">
<select id="speed" aria-label="Playback speed"><option value="800" selected>Detailed</option>
<option value="90">Normal</option><option value="20">Fast</option></select>
<small id="progress"></small></footer>
<script>
)HTML";

constexpr auto controls = R"HTML(
const el = id => document.getElementById(id);
const teal='#08776e', orange='#c45815', gray='#647988', blue='#315cd1';
const loops=constraints.filter(e=>e[2]);
const accepted=scans.filter(s=>s[2]>=0);
const events=[];
let last=-1, batch=0;
scans.forEach((s,i)=>{
    if(last>=0) events.push({i,last,batch,stage:'Predict'}, {i,last,batch,stage:'Match'});
    events.push({i,last,batch,stage:'Add'});
    if(s[2]>=0) last=s[2];
    if(updates[batch]?.[0]===i){
        events.push({i,batch,stage:'Optimize'});
        batch++;
    }
});
if(accepted.length && covariance.length===accepted.length){
    events.push({stage:'Uncertainty',batch:updates.length});
    el('pose').max=accepted.length-1;
    el('pose').value=accepted.length-1;
}
const slider=el('step');
slider.max=events.length-1;
function posesBefore(batch,n){
    const corrected=batch ? updates[batch-1][3] : [];
    return corrected.concat(predictions.slice(corrected.length,n));
}
function view(id,poses,padding){
    const canvas=el(id), c=canvas.getContext('2d'), w=canvas.width,h=canvas.height;
    c.clearRect(0,0,w,h);
    let left=Infinity,right=-Infinity,bottom=Infinity,top=-Infinity;
    for(const [x,y] of poses){
        left=Math.min(left,x);right=Math.max(right,x);bottom=Math.min(bottom,y);top=Math.max(top,y);
    }
    const scale=Math.min(w/(right-left+2*padding),h/(top-bottom+2*padding));
    const X=x=>w/2+scale*(x-(left+right)/2), Y=y=>h/2-scale*(y-(bottom+top)/2);
    function path(points,color,width=3,dash=[]){
        c.beginPath();c.setLineDash(dash);c.lineWidth=width;c.strokeStyle=color;
        for(const [x,y] of points)c.lineTo(X(x),Y(y));
        c.stroke();c.setLineDash([]);
    }
    function dot([x,y],color,r){
        c.fillStyle=color;c.beginPath();c.arc(X(x),Y(y),r,0,2*Math.PI);c.fill();
    }
    function robot([x,y,a],color){
        c.save();c.translate(X(x),Y(y));c.rotate(-a);c.fillStyle=color;
        c.beginPath();c.moveTo(18,0);c.lineTo(-11,-11);c.lineTo(-6,0);c.lineTo(-11,11);
        c.closePath();c.fill();c.strokeStyle='white';c.lineWidth=2;c.stroke();c.restore();
    }
    function scan([x,y,a],pts,color,size,stride=1){
        const cos=Math.cos(a),sin=Math.sin(a);
        c.fillStyle=color;
        for(let k=0;k<pts.length;k+=2*stride){
            const u=pts[k],v=pts[k+1];
            c.fillRect(X(x+cos*u-sin*v),Y(y+sin*u+cos*v),size,size);
        }
    }
    function ellipse([x,y],{major,minor,angle},color){
        c.beginPath();
        // Canvas y points down, reversing the world-frame angle.
        c.ellipse(X(x),Y(y),major*scale,minor*scale,-angle,0,2*Math.PI);
        c.strokeStyle=color;c.lineWidth=2.5;c.stroke();
    }
    const meters=Math.pow(10,Math.floor(Math.log10(150/scale)));
    c.fillStyle='#365363';c.font='19px system-ui';
    c.fillRect(18,h-20,meters*scale,3);c.fillText(meters+' m',18,h-28);
    return {path,dot,robot,scan,ellipse};
}
function relative([x,y,a],[u,v,b]){
    return [(u-x)*Math.cos(a)+(v-y)*Math.sin(a),(v-y)*Math.cos(a)-(u-x)*Math.sin(a),
            Math.atan2(Math.sin(b-a),Math.cos(b-a))];
}
function motion(p){
    return p[0].toFixed(3)+' m, '+p[1].toFixed(3)+' m, '+(p[2]*180/Math.PI).toFixed(2)+'°';
}
function drawLoops(map,poses){
    let count=0;
    for(const [from,to] of loops){
        if(to>=poses.length)break;
        map.path([poses[from],poses[to]],'#a52a85',4);
        map.dot(poses[from],'#a52a85',6);
        count++;
    }
    const n=poses.length;
    el('stats').textContent=n+' poses · '+(Math.max(0,n-1)+count)+' edges · '+count+' loops';
}
function buildFrame({i,last,batch,stage}){
    const [time,raw,id,points]=scans[i];
    const added=stage==='Add' && id>=0;
    const n=added?id+1:last+1;
    const nodes=posesBefore(batch,n);
    const guess=last>=0?relative(accepted[last][1],raw):[0,0,0];
    let pose=predictions[id] || raw;
    if((stage==='Predict' || id<0) && last>=0){
        const [x,y,a]=nodes[last], [u,v,w]=guess;
        pose=[x+u*Math.cos(a)-v*Math.sin(a),y+u*Math.sin(a)+v*Math.cos(a),a+w];
    }
    const map=view('map',[...nodes,pose],5);
    for(let k=0;k<n;k++)map.scan(nodes[k],accepted[k][3],'#566f801f',2,Math.max(1,Math.ceil(n/90)));
    map.scan(pose,points,orange,3);
    map.path(nodes,teal,4);
    for(const p of nodes)map.dot(p,teal,4);
    if(last>=0)map.path([nodes[last],pose],added?blue:orange,6,added?[]:[5,4]);
    if(n)map.dot(nodes[0],'#192e42',8);
    map.robot(pose,added?blue:orange);
    drawLoops(map,nodes);
    el('phase').textContent='Scan '+(i+1)+' / '+scans.length+' · '+(time-scans[0][0]).toFixed(2)+' s';
    el('caption').textContent=last<0?'Fix pose 0 at the origin. Orange dots show the first laser scan.':
        stage==='Predict'?'Wheel odometry predicts the next pose. The orange arrow shows its heading.':
        stage==='Match'?'Align the orange scan to the previous scan. The graph still holds the previous poses.':
        added?'Added pose '+id+' and ICP edge '+last+' → '+id+'. The node starts at the ICP estimate.':
        'ICP failed. Keep the last accepted scan as the reference.';
    const loop=added && loops.find(pair=>pair[1]===id);
    if(loop)el('caption').textContent+=' Loop closure added from pose '+loop[0]+' to '+id+'.';
    const local=view('local',[[0,0]],4);
    const match=id>0?edges[id-1]:null;
    const transform=stage==='Predict'||!match?guess:match;
    if(last>=0)local.scan([0,0,0],accepted[last][3],blue,4);
    local.scan(transform,points,orange,3);
    local.dot([0,0],blue,6);local.robot(transform,orange);
    el('title').textContent=last<0?'First scan':stage==='Predict'?'1 · Odometry prediction':
        stage==='Match'?'2 · ICP alignment':added?'3 · Insert node and edge':'3 · Skip scan';
    el('detail').textContent='Blue · previous scan    Orange · current scan\n'+points.length/2+' laser returns'+
        (last<0?'':'\nOdometry (x, y, yaw)\n'+motion(guess)+(stage==='Predict'?'':match?'\nICP measurement\n'+motion(match):'\nNo converged match'));
}
function optimizeFrame(k){
    const [scanIndex,before,cost,poses]=updates[k];
    const previous=posesBefore(k,poses.length);
    const initial=accepted.slice(0,poses.length).map(s=>s[1]);
    const map=view('map',initial.concat(poses),4);
    poses.forEach((p,i)=>map.scan(p,accepted[i][3],'#425e722a',2,3));
    map.path(initial,orange,4,[9,6]);
    map.path(poses,teal,4);
    poses.forEach(p=>map.dot(p,teal,3));
    map.dot(poses[0],'#192e42',8);
    el('phase').textContent='Optimization '+(k+1)+' / '+updates.length+' · after scan '+(scanIndex+1);
    drawLoops(map,poses);
    el('caption').textContent='Orange dashes show odometry. Teal shows the updated poses. Each scan moves with its pose.';
    el('title').textContent='Pose corrections';
    const local=view('local',previous.concat(poses),3);
    local.path(previous,gray);local.path(poses,teal);
    let largest=0;
    poses.forEach(([x,y],i)=>{
        largest=Math.max(largest,Math.hypot(x-previous[i][0],y-previous[i][1]));
        if(i%Math.ceil(poses.length/24)===0)local.path([previous[i],poses[i]],blue,1.5);
    });
    el('detail').textContent='Gray · before    Teal · after\nBlue lines connect corresponding poses.\nLargest move · '+largest.toPrecision(3)+' m\nHuber cost · '+before.toExponential(3)+' → '+cost.toExponential(3)+(cost>before?'\nError increased on this step.':'');
}
// Eigenvalues and principal direction of the symmetric 2D position block.
function confidenceEllipse([xx,xy,yy]){
    const gap=Math.hypot(xx-yy,2*xy);
    const radius=value=>Math.sqrt(5.991*Math.max(0,value));
    return {major:radius((xx+yy+gap)/2),minor:radius((xx+yy-gap)/2),
            angle:0.5*Math.atan2(2*xy,xx-yy)};
}
function uncertaintyFrame(){
    const poses=posesBefore(updates.length,accepted.length);
    const id=+el('pose').value, pose=poses[id];
    const map=view('map',poses,4);
    poses.forEach((p,i)=>map.scan(p,accepted[i][3],'#425e722a',2,3));
    map.path(poses,teal,3);
    drawLoops(map,poses);
    const stride=Math.ceil(poses.length/45);
    for(let i=1;i<poses.length;i+=stride)map.ellipse(poses[i],confidenceEllipse(covariance[i]),blue);
    const shape=confidenceEllipse(covariance[id]);
    map.dot(pose,orange,5);
    if(id)map.ellipse(pose,shape,orange);
    el('phase').textContent='Final map · 95% position ellipses';
    el('caption').textContent='Blue ellipses are shown at map scale every '+stride+' poses. Orange marks the selected pose.';
    el('title').textContent='Pose '+id+' · position uncertainty';
    const limit=Math.max(0.01,shape.major*1.35);
    const local=view('local',[[0,0]],limit);
    local.path([[-limit,0],[limit,0]],'#cbd5df',2);
    local.path([[0,-limit],[0,limit]],'#cbd5df',2);
    if(id)local.ellipse([0,0],shape,orange);
    local.dot([0,0],teal,5);
    const cm=r=>(r*100).toFixed(2)+' cm';
    el('detail').textContent=id?'95% semi-axes · '+cm(shape.major)+' × '+cm(shape.minor)+
        '\nWorld axes · x right, y up\nLocal Gaussian estimate with final Huber weights.':
        'Pose zero is fixed at the origin. Its covariance is zero.';
}
let index=0,timer;
function show(i){
    index=Math.max(0,Math.min(+slider.max,i));slider.value=index;
    const event=events[index];
    const optimizing=event.stage==='Optimize';
    el('inspect').hidden=event.stage!=='Uncertainty';
    if(!el('matrices').hidden){
        const n=event.stage==='Uncertainty'?accepted.length:
            event.stage==='Optimize'?updates[event.batch][3].length:
            event.stage==='Add' && scans[event.i][2]>=0?scans[event.i][2]+1:event.last+1;
        matrixFrame(posesBefore(event.batch+Number(event.stage==='Optimize'),n));
    }
    else if(event.stage==='Uncertainty')uncertaintyFrame();
    else if(optimizing)optimizeFrame(event.batch);
    else buildFrame(event);
    el('opt').disabled=event.batch+Number(optimizing)>=updates.length;
    el('progress').textContent=(index+1)+' / '+(+slider.max+1);
    el('build').classList.toggle('active',!optimizing);
    el('opt').classList.toggle('active',optimizing && index<+slider.max);
    el('end').classList.toggle('active',index===+slider.max);
}
function stop(){clearTimeout(timer);timer=null;el('play').textContent='Play';}
function seek(i){stop();show(i);}
function advance(){
    if(index===+slider.max){stop();return;}
    timer=setTimeout(()=>{show(index+1);advance();},events[index].stage==='Optimize'?Math.max(300,+el('speed').value):+el('speed').value);
}
el('play').onclick=()=>{
    if(timer){stop();return;}
    if(index===+slider.max)show(0);
    el('play').textContent='Pause';advance();
};
el('build').onclick=()=>seek(0);
el('opt').onclick=()=>seek(events.findIndex((e,i)=>i>index && e.stage==='Optimize'));
el('end').onclick=()=>seek(+slider.max);
el('back').onclick=()=>seek(index-1);
el('next').onclick=()=>seek(index+1);
slider.oninput=()=>seek(+slider.value);
el('pose').oninput=uncertaintyFrame;
el('anchor').onchange=el('includeLoops').onchange=()=>seek(index);
el('matrixMode').onclick=()=>{
    stop();
    const open=el('matrices').hidden;
    el('matrices').hidden=!open;
    el('replay').hidden=open;
    el('matrixMode').classList.toggle('active',open);
    el('matrixMode').setAttribute('aria-pressed',String(open));
    show(open && index===0?(updates.length?events.findIndex(e=>e.stage==='Optimize'):+slider.max):index);
};
show(0);
</script></html>)HTML";
