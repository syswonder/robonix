// Port of b3798b8's CostmapPanel/mapPoint, using Scene's existing plain JS page.
// The 3D toggle renders the downsampled lidar cloud in a three.js viewport.
window.createOutdoorCostmaps = function(container, tr, svgNode) {
  const keys=['global','local'], layers={};
  const isPoint=p=>Number.isFinite(p?.x)&&Number.isFinite(p?.y);
  const isPose=p=>isPoint(p)&&Number.isFinite(p.yaw);
  const isTimedPose=p=>isPose(p)&&Number.isFinite(p.age_s);
  function validCostmap(data){
    return isPose(data?.origin)&&Number.isInteger(data.width)&&data.width>0
      &&Number.isInteger(data.height)&&data.height>0&&Number.isFinite(data.resolution)&&data.resolution>0
      &&Number.isFinite(data.age_s)&&typeof data.image==='string'
      &&/^data:image\/png;base64,[A-Za-z0-9+/]+={0,2}$/.test(data.image);
  }
  let active=false,follow=true,view={x:0,y:0,width:24},aspect=1.6,drag=null,clock=null;
  const controls=document.createElement('div');controls.className='od-cost-controls';
  const heading=document.createElement('strong');heading.textContent=tr('overlayCostmap');controls.append(heading);
  const enabled={global:true,local:true},gridLabels=[];
  keys.forEach(key=>{
    const label=document.createElement('label'),input=document.createElement('input');
    label.className='od-cost-'+key;input.type='checkbox';input.checked=true;
    input.onchange=()=>{enabled[key]=input.checked;draw();};
    label.append(input,document.createTextNode(tr(key+'Layer')));controls.append(label);gridLabels.push(label);
  });
  function button(text,action){const b=document.createElement('button');b.textContent=text;b.onclick=action;controls.append(b);return b;}
  const locate=button(tr('locateRobot'),()=>{follow=true;view.width=24;draw();});
  const wholeMap=button(tr('wholeMap'),fit);
  const interaction=document.createElement('span');controls.append(interaction);
  const status=document.createElement('div');status.className='od-cost-status';status.setAttribute('role','status');
  const svg=svgNode('svg',{class:'od-cost-canvas',role:'img','aria-label':tr('overlayCostmap')});
  const defs=svgNode('defs',{}),grid=svgNode('pattern',{id:'od-cost-grid',width:1,height:1,patternUnits:'userSpaceOnUse'});
  grid.append(svgNode('path',{d:'M 1 0 L 0 0 0 1',fill:'none',stroke:'#57656b','stroke-width':.015}));
  defs.append(grid);
  const footer=document.createElement('div');footer.className='od-cost-footer';footer.textContent=tr('overlayLegend');
  container.append(controls,status,svg,footer);
  const elapsed=layer=>(performance.now()-layer.received)/1000;
  const age=layer=>layer.data.age_s+elapsed(layer);
  function usable(layer){const d=layer.data;return isTimedPose(d.map_from_frame)&&(d.frame_id==='map'||d.map_from_frame.age_s+elapsed(layer)<3);}
  // Frame-local to map ENU; never silently treat odom as map.
  function mapPoint(d,p){const tf=d.map_from_frame,c=Math.cos(tf.yaw),s=Math.sin(tf.yaw);return{x:tf.x+c*p.x-s*p.y,y:tf.y+s*p.x+c*p.y};}
  function robotLayer(){return [layers.local,layers.global].find(l=>l?.data&&usable(l)&&age(l)<3&&isTimedPose(l.data.robot)&&l.data.robot.age_s+elapsed(l)<3);}
  function fit(){
    const layer=[layers.global,layers.local].find(l=>l?.data&&usable(l));if(!layer)return;
    const d=layer.data,o=mapPoint(d,d.origin),yaw=d.origin.yaw+d.map_from_frame.yaw,w=d.width*d.resolution,h=d.height*d.resolution;
    follow=false;view={x:o.x+(Math.cos(yaw)*w-Math.sin(yaw)*h)/2,y:-o.y-(Math.sin(yaw)*w+Math.cos(yaw)*h)/2,
      width:Math.max(Math.abs(Math.cos(yaw)*w)+Math.abs(Math.sin(yaw)*h),aspect*(Math.abs(Math.sin(yaw)*w)+Math.abs(Math.cos(yaw)*h)))*1.1};draw();
  }
  function draw(){
    if(!showing2d()||!svg.clientWidth||!svg.clientHeight)return;
    aspect=svg.clientWidth/svg.clientHeight;
    const robotSource=robotLayer(),robot=robotSource?.data.robot,point=robot?mapPoint(robotSource.data,robot):null;
    if(follow&&point){view.x=point.x;view.y=-point.y;}
    interaction.textContent=tr(follow?'following':'freeBrowse')+' · '+tr('panZoom');locate.classList.toggle('primary',follow);
    const problems=cloudError?[cloudError]:[];
    keys.forEach(key=>{
      const layer=layers[key];if(!layer)return;
      if(layer.error)problems.push(tr(key+'Costmap')+': '+layer.error);
      if(layer.data){
        problems.push(tr(key+'Costmap')+' '+layer.data.resolution.toFixed(2)+' m / '+age(layer).toFixed(1)+' s'+(age(layer)>=3?' · '+tr('costmapStale'):'')+(!usable(layer)?' · '+tr('frameUnaligned'):''));
        if(layer.data.overlay_warnings?.length)problems.push(...layer.data.overlay_warnings.map(key=>tr(key)));
      }
    });
    status.textContent=(keys.some(key=>layers[key]?.data)?tr('mapOverlay'):tr('waitingCostmap'))+' · '+problems.join(' · ');
    svg.setAttribute('viewBox',`${view.x-view.width/2} ${view.y-view.width/aspect/2} ${view.width} ${view.width/aspect}`);
    const background=svgNode('rect',{x:view.x-view.width/2,y:view.y-view.width/aspect/2,
      width:view.width,height:view.width/aspect,fill:'url(#od-cost-grid)'});
    const nodes=[defs,background];
    keys.forEach(key=>{
      const layer=layers[key];if(!layer?.data||!enabled[key]||!usable(layer))return;
      const d=layer.data,o=mapPoint(d,d.origin),yaw=d.origin.yaw+d.map_from_frame.yaw;
      const group=svgNode('g',{'data-layer':key,
        transform:`translate(${o.x} ${-o.y}) rotate(${-yaw*180/Math.PI}) scale(${d.resolution})`,
        opacity:age(layer)>=3?.3:1});
      const dimensions={x:0,y:-d.height,width:d.width,height:d.height};
      group.append(svgNode('image',{...dimensions,href:d.image,style:'image-rendering:pixelated'}),
        svgNode('rect',{...dimensions,fill:'none',stroke:key==='global'?'#bd79ff':'#22d3ee',
          'stroke-width':1.5,'vector-effect':'non-scaling-stroke'}));
      nodes.push(group);
    });
    if(robotSource){
      const d=robotSource.data;
      if(Array.isArray(d.path)&&d.path.every(isPoint)){
        const points=d.path.map(p=>{const v=mapPoint(d,p);return `${v.x},${-v.y}`;}).join(' ');
        nodes.push(svgNode('polyline',{'data-overlay':'path',points,fill:'none',stroke:'#ffdd75',
          'stroke-width':2.5,'vector-effect':'non-scaling-stroke'}));
      }
      const marker=svgNode('g',{'data-overlay':'robot',
        transform:`translate(${point.x} ${-point.y}) rotate(${-(robot.yaw+d.map_from_frame.yaw)*180/Math.PI})`});
      marker.append(svgNode('circle',{r:.3,fill:'#1576e7',stroke:'white','stroke-width':1.5,
        'vector-effect':'non-scaling-stroke'}),
        svgNode('path',{d:'M .55 0 L -.16 -.2 L -.16 .2 Z',fill:'white'}));
      nodes.push(marker);
    }
    svg.replaceChildren(...nodes);
  }
  new ResizeObserver(draw).observe(svg);
  svg.addEventListener('pointerdown',e=>{if(e.button!==0)return;svg.setPointerCapture(e.pointerId);drag={x:e.clientX,y:e.clientY,view:{...view}};follow=false;draw();});
  svg.addEventListener('pointermove',e=>{if(!drag)return;const ratio=drag.view.width/svg.clientWidth;view={...drag.view,x:drag.view.x-(e.clientX-drag.x)*ratio,y:drag.view.y-(e.clientY-drag.y)*ratio};draw();});
  svg.addEventListener('pointerup',()=>drag=null);svg.addEventListener('pointercancel',()=>drag=null);
  svg.addEventListener('wheel',e=>{
    e.preventDefault();follow=false;
    const box=svg.getBoundingClientRect(),dx=e.clientX-box.left-box.width/2,dy=e.clientY-box.top-box.height/2;
    const width=Math.max(2,Math.min(500,view.width*Math.exp(e.deltaY*.001)));
    view={width,x:view.x+dx*(view.width-width)/box.width,y:view.y+dy*(view.width-width)/box.width};draw();
  },{passive:false});
  const showing2d=()=>active&&!document.hidden&&mode==='2d';
  keys.forEach(key=>{
    // The global and local Nav2 grids publish at 2 Hz and 5 Hz respectively.
    const period=key==='global'?500:200;
    const layer=layers[key]={data:null,received:0,error:'',busy:false,timer:null,controller:null,retryMs:0};
    layer.poll=async()=>{
      if(!showing2d()||layer.busy)return;
      const started=performance.now(),controller=new AbortController();
      layer.busy=true;layer.controller=controller;
      const timeout=setTimeout(()=>controller.abort(),2500);
      try{
        const response=await fetch('/api/outdoor/costmaps/'+key,{cache:'no-store',signal:controller.signal});
        const data=await response.json();if(!response.ok)throw Error(data.detail||data.error||response.statusText);
        if(!validCostmap(data))throw Error(tr('invalidCostmapGeometry'));
        const bitmap=new Image();bitmap.src=data.image;await bitmap.decode();
        if(layer.controller!==controller)return;
        layer.data=data;layer.received=performance.now();layer.retryMs=0;layer.error='';draw();
      }catch(e){
        if(layer.controller===controller){
          layer.retryMs=Math.min(4000,2*layer.retryMs||1000);
          layer.error=tr('costmapUnavailable')+(e.name==='AbortError'?'':': '+e.message);draw();
        }
      }finally{
        clearTimeout(timeout);layer.busy=false;layer.controller=null;
        if(showing2d())layer.timer=setTimeout(layer.poll,layer.retryMs||Math.max(0,period-(performance.now()-started)));
      }
    };
  });

  // --- 3D lidar cloud view (three.js, deferred scripts from outdoor.html) ---
  let mode='2d', holder=null, canvas3d=null, renderer=null, scene3d=null, camera3d=null,
      controls3d=null, cloudGeo=null, cloudTimer=null, cloudRequest=null, raf=null, cloudError='';
  const view3d=button(tr('view3dCloud'),()=>{
    if(mode==='2d'&&!ensure3d()){
      cloudError=tr('cloudUnavailable');
      status.textContent=cloudError;
      return;
    }
    cloudError='';
    mode=mode==='2d'?'3d':'2d';
    update();
  });
  function ensure3d(){
    if(holder)return true;
    if(!window.THREE)return false;
    if(!window.THREE.OrbitControls)return false;
    try{
      holder=document.createElement('div');holder.className='od-cost-3d';holder.hidden=true;
      canvas3d=document.createElement('canvas');canvas3d.className='od-cost-canvas';holder.append(canvas3d);
      renderer=new THREE.WebGLRenderer({canvas:canvas3d,antialias:true});
      renderer.setPixelRatio(window.devicePixelRatio||1);
      scene3d=new THREE.Scene();scene3d.background=new THREE.Color('#151b24');
      camera3d=new THREE.PerspectiveCamera(60,1,0.1,120);
      camera3d.position.set(6,5,4);
      controls3d=new THREE.OrbitControls(camera3d,canvas3d);
      controls3d.target.set(0,0,0);controls3d.enableDamping=true;
      scene3d.add(new THREE.GridHelper(24,24,0x57656b,0x242f3a));
      scene3d.add(new THREE.AxesHelper(1.2));
      cloudGeo=new THREE.BufferGeometry();
      const mat=new THREE.PointsMaterial({size:0.05,vertexColors:true,sizeAttenuation:true});
      const points=new THREE.Points(cloudGeo,mat);
      // base_link is Z-up; Three.js uses Y-up. Keep raw Z for height colours.
      points.rotation.x=-Math.PI/2;
      scene3d.add(points);
      container.insertBefore(holder,footer);
      new ResizeObserver(resize3d).observe(holder);
    }catch(e){
      controls3d?.dispose();renderer?.dispose();holder.remove();
      controls3d=renderer=holder=null;
      return false;
    }
    return true;
  }
  function resize3d(){
    if(!renderer||!holder)return;
    const w=holder.clientWidth||1,h=holder.clientHeight||1;
    renderer.setSize(w,h,false);camera3d.aspect=w/h;camera3d.updateProjectionMatrix();
  }
  function frame3d(){
    if(!showing3d())return;
    controls3d.update();renderer.render(scene3d,camera3d);
    raf=requestAnimationFrame(frame3d);
  }
  // Height colouring: blue at ground level through green to red at 1.5 m+.
  function cloudColors(count,zs){
    const colours=new Float32Array(count*3),mix=(a,b,t)=>a+(b-a)*Math.max(0,Math.min(1,t));
    const low=[0.25,0.45,0.85],mid=[0.25,0.75,0.45],high=[0.95,0.3,0.2];
    for(let i=0;i<count;i++){
      const t=zs[i]/1.5,from=t<1?low:mid,to=t<1?mid:high,u=t<1?t:t-1;
      colours[i*3]=mix(from[0],to[0],u);colours[i*3+1]=mix(from[1],to[1],u);colours[i*3+2]=mix(from[2],to[2],u);
    }
    return colours;
  }
  const showing3d=()=>active&&!document.hidden&&mode==='3d';
  async function poll3d(){
    cloudTimer=null;
    if(!showing3d()||cloudRequest)return;
    const controller=new AbortController();
    cloudRequest=controller;
    const timeout=setTimeout(()=>controller.abort(),2500);
    try{
      const response=await fetch('/api/outdoor/clouds',{cache:'no-store',signal:controller.signal});
      const data=await response.json();
      if(cloudRequest!==controller)return;
      if(!response.ok)throw Error(data.detail||data.error||response.statusText);
      const raw=atob(data.points_b64),bytes=new Uint8Array(raw.length);
      for(let i=0;i<raw.length;i++)bytes[i]=raw.charCodeAt(i);
      const xyz=new Float32Array(bytes.buffer,bytes.byteOffset,Math.floor(raw.length/4));
      const count=data.count,positions=xyz.slice(0,count*3);
      const zs=new Float32Array(count);for(let i=0;i<count;i++)zs[i]=positions[i*3+2];
      cloudGeo.setAttribute('position',new THREE.BufferAttribute(positions,3));
      cloudGeo.setAttribute('color',new THREE.BufferAttribute(cloudColors(count,zs),3));
      cloudGeo.computeBoundingSphere();
      status.textContent=tr('view3dCloud')+' · '+count;
    }catch(e){
      if(cloudRequest===controller)status.textContent=tr('cloudUnavailable')+(e.name==='AbortError'?'':': '+e.message);
    }finally{
      clearTimeout(timeout);
      if(cloudRequest===controller){
        cloudRequest=null;
        if(showing3d())cloudTimer=setTimeout(poll3d,1000);
      }
    }
  }
  function sync3d(){
    const is3d=mode==='3d';
    svg.toggleAttribute('hidden',is3d);
    view3d.classList.toggle('primary',is3d);
    if(holder)holder.hidden=!is3d;
    for(const item of [...gridLabels,locate,wholeMap,interaction,footer])item.hidden=is3d;
    heading.textContent=tr(is3d?'view3dCloud':'overlayCostmap');
    view3d.textContent=tr(is3d?'overlayCostmap':'view3dCloud');
    if(!showing3d()){
      if(raf!==null)cancelAnimationFrame(raf);
      clearTimeout(cloudTimer);
      cloudRequest?.abort();
      raf=cloudTimer=cloudRequest=null;
      return;
    }
    resize3d();
    if(raf===null)raf=requestAnimationFrame(frame3d);
    if(cloudTimer===null&&!cloudRequest){
      status.textContent=tr('cloudWaiting');
      poll3d();
    }
  }

  function update(){
    clearInterval(clock);
    sync3d();
    keys.forEach(key=>{
      const l=layers[key];clearTimeout(l.timer);
      if(showing2d())l.poll();
      else{l.controller?.abort();l.controller=null;l.retryMs=0;}
    });
    if(showing2d()){clock=setInterval(draw,250);draw();}
  }
  document.addEventListener('visibilitychange',update);
  return {setActive(value){if(value===active)return;active=value;container.hidden=!value;update();}};
};
