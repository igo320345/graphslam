#pragma once

// Structural patterns only. No dense matrices or extra factorizations during replay.
constexpr auto matrixControls = R"JS(
let selectedEdge=null;
function matrixFrame(poses){
    const n=poses.length, fixed=Number(el('anchor').checked);
    const free=Math.max(0,n-fixed);
    const list=constraints.filter(([i,j,loop])=>i<n && j<n && (!loop || el('includeLoops').checked));
    const m=list.length;
    const edgeSlider=el('edgeIndex');
    let k=list.indexOf(selectedEdge);
    if(k<0)k=m-1;
    edgeSlider.max=Math.max(0,m-1);
    edgeSlider.value=Math.max(0,k);
    edgeSlider.disabled=!m;
    function select(row){
        selectedEdge=list[row];
        stop();
        matrixFrame(poses);
    }
    edgeSlider.oninput=()=>select(+edgeSlider.value);
    const purple='#a52a85';
    const color=row=>list[row][2]?purple:teal;
    const panels=['network','adj','jac','hess'].map(id=>{
        const canvas=el(id), c=canvas.getContext('2d');
        c.clearRect(0,0,canvas.width,canvas.height);
        return {canvas,c,targets:[]};
    });
    const [graph,A,J,H]=panels;
    function mark(panel,x,y,w,h,row,fill,highlight=false){
        const c=panel.c;
        if(!highlight)panel.targets.push([x,y,row]);
        const width=Math.max(highlight?19:3,w*0.88), height=Math.max(highlight?19:3,h*0.88);
        if(highlight){
            c.fillStyle='white';
            c.fillRect(x-width/2-3,y-height/2-3,width+6,height+6);
        }
        c.fillStyle=highlight?orange:fill;
        c.fillRect(x-width/2,y-height/2,width,height);
    }
    function matrix(panel,rows,cols){
        const dx=860/Math.max(1,cols),dy=860/Math.max(1,rows);
        const c=panel.c;
        c.fillStyle='white';c.fillRect(20,20,860,860);
        c.fillStyle='#dee7eb';
        const stride=Math.max(1,Math.ceil(Math.max(rows,cols)/8));
        for(let i=stride;i<cols;i+=stride)c.fillRect(20+i*dx,20,2,860);
        for(let i=stride;i<rows;i+=stride)c.fillRect(20,20+i*dy,860,2);
        return (r,col,row,fill,highlight)=>mark(panel,20+(col+.5)*dx,20+(r+.5)*dy,dx,dy,row,fill,highlight);
    }
    const adj=matrix(A,n,n), jac=matrix(J,m,free), hess=matrix(H,free,free);
    const xs=poses.map(p=>p[0]),ys=poses.map(p=>p[1]);
    const mid=v=>(Math.min(...v)+Math.max(...v))/2;
    const span=v=>Math.max(...v)-Math.min(...v);
    const scale=810/Math.max(span(xs),span(ys),0.01),cx=mid(xs),cy=mid(ys);
    const points=poses.map(([x,y])=>[450+(x-cx)*scale,450-(y-cy)*scale]);
    function drawEdge(row,highlight=false){
        const [i,j]=list[row],fill=color(row);
        const [x,y]=points[i],[u,v]=points[j], c=graph.c;
        c.beginPath();c.moveTo(x,y);c.lineTo(u,v);
        c.lineWidth=highlight?13:6;c.strokeStyle=highlight?orange:fill;c.stroke();
        if(highlight){
            for(const p of [points[i],points[j]]){
                c.fillStyle=orange;c.beginPath();c.arc(...p,13,0,2*Math.PI);c.fill();
            }
        }else graph.targets.push([x,y,row,u,v]);
        adj(i,j,row,fill,highlight);adj(j,i,row,fill,highlight);
        for(const [a,b] of [[i,j],[j,i]]){
            if(a<fixed)continue;
            jac(row,a-fixed,row,fill,highlight);
            hess(a-fixed,a-fixed,row,'#293e52',highlight);
            if(b>=fixed)hess(a-fixed,b-fixed,row,fill,highlight);
        }
    }
    for(let row=0;row<m;row++)drawEdge(row);
    if(m)drawEdge(k,true);
    for(const panel of panels){
        panel.canvas.onclick=event=>{
            const rect=panel.canvas.getBoundingClientRect();
            const x=(event.clientX-rect.left)*900/rect.width,y=(event.clientY-rect.top)*900/rect.height;
            let nearest=-1,distance=Infinity;
            for(const [a,b,row,u=a,v=b] of panel.targets){
                const dx=u-a,dy=v-b;
                const t=Math.max(0,Math.min(1,((x-a)*dx+(y-b)*dy)/(dx*dx+dy*dy||1)));
                const d=Math.hypot(x-a-t*dx,y-b-t*dy);
                if(d<distance){distance=d;nearest=row;}
            }
            if(nearest>=0)select(nearest);
        };
    }
    el('matrixCount').textContent=n+' poses · '+m+' edges';
    el('adjSize').textContent=n+' × '+n+' · pose × pose';
    el('jacSize').textContent=3*m+' × '+3*free+' · residual × variable';
    el('hessSize').textContent=3*free+' × '+3*free+' · variable × variable';
    el('edgeLabel').textContent='';
    if(!m){
        el('contribution').textContent='Advance the replay to insert the first edge.';
        return;
    }
    const [i,j,loop]=list[k];
    const ids=[i,j].filter(id=>id>=fixed);
    const blocks=ids.flatMap(a=>ids.map(b=>'('+a+', '+b+')'));
    el('edgeLabel').textContent='#'+k+' · '+(loop?'Loop closure':'Sequential')+' · '+i+' → '+j;
    el('contribution').textContent='A links poses '+i+' and '+j+' in both directions. '+
        'Block row '+k+' of J touches '+(ids.length===1?'pose ':'poses ')+ids.join(' and ')+
        '. Its contribution to H has blocks '+blocks.join(', ')+' in pose IDs. '+
        (fixed?'Pose 0 stays in A and is omitted from J and H.':'All pose columns are present. The graph has three free global motions.');
}
)JS";
