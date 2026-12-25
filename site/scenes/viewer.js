import * as THREE from 'three';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';

const { Vector3, Quaternion } = THREE;
const UP = new Vector3(0, 1, 0);
const LEFT = new Vector3(0, 0, -1);
const FORWARD = new Vector3(1, 0, 0);
const color = {
  concrete: 0xffffff, slabEdge: 0xd5e0ec,
  fixture: 0xdde5ee, guard: 0xdde5ee, terrain: 0xe6edf5, dock: 0xdde5ee,
  surface: 0xcfe2f6, axle: 0xdfe3e8, actor: 0xff5b3a, mast: 0xdfe3e8, trim: 0xb5cfea, edge: 0xdfe3e8,
  path: 0x1f8ff0, pad: 0xdde5ee, amber: 0xffc928, casterFloor: 0xffffff,
};
// Flat colours for the parts of the model kit, by material name.
const paint = {
  'RAL blue grey, satin powder coat': 0xffc928, 'Anodised panel': 0x1b1d22, 'Brushed steel': 0xffffff,
  'Silver fastener': 0x1b1d22, 'Moulded EPDM': 0x1b1d22, 'Tire tread': 0x1b1d22, 'Textured polymer': 0x1b1d22,
  'Ivory screen print': 0x1b1d22, 'Safety amber': 0xffc928, 'E-stop red': 0xff5b3a, 'Optical lens': 0x1f5ff2,
  'Registration blue': 0xc8f036, 'Station anodised aluminium': 0xffffff, 'Placard PVC': 0xffffff,
};
const paintByPart = [
  [/^Top.service.cover/, 0xff5b3a], [/^(WHEEL_[LR]|Caster).hub/, 0xff5b3a], [/^Trailing.fork.bridge/, 0xff5b3a],
  [/^Lower.structural.tray/, 0xdfe3e8], [/^QR.stand.foot/, 0x1b1d22], [/^cone/, 0xff5b3a],
];
// Two hard steps of light, so the parts read as drawn objects.
const steps = new THREE.DataTexture(new Uint8Array([176, 255]), 2, 1, THREE.RedFormat);
steps.minFilter = steps.magFilter = THREE.NearestFilter;
steps.needsUpdate = true;
const ZERO = new Vector3();
// Front layout: the drive axle sits at the rear, so the body moves forward over it.
const FRONT_BODY_SHIFT = .19;

const xyz = (x, y, z) => new Vector3(x, z, -y);

function locate(samples, t) {
  let low = 0, high = samples.length - 1;
  while (low < high) {
    const mid = Math.ceil((low + high) / 2);
    if (samples[mid][0] <= t) low = mid;
    else high = mid - 1;
  }
  return low;
}

export function sampleAt(samples, t) {
  if (!samples.length) return null;
  const i = locate(samples, t);
  const a = samples[i], b = samples[i + 1];
  if (!b || t <= a[0]) return a;
  const f = (t - a[0]) / (b[0] - a[0]);
  return a.map((v, j) => {
    const delta = b[j] - v;
    return j === 4 || j === 5 ? v + Math.atan2(Math.sin(delta), Math.cos(delta)) * f : v + delta * f;
  });
}

export function latestAt(events, t) {
  return events.length && events[0][0] <= t ? events[locate(events, t)] : null;
}

function fit(track) {
  const { setup } = track;
  const points = track.samples.map(p => p.slice(1, 3));
  points.push(...setup.markers, ...setup.targets);
  if (setup.layout === 'front') for (const [, x, y,, yaw] of track.samples) points.push([x + .45*Math.cos(yaw), y + .45*Math.sin(yaw)]);
  for (const b of setup.boxes) {
    points.push([b.p[0] - b.d[0]/2, b.p[1] - b.d[1]/2], [b.p[0] + b.d[0]/2, b.p[1] + b.d[1]/2]);
  }
  const x = points.map(p=>p[0]), y = points.map(p=>p[1]);
  const x0 = Math.min(...x), x1 = Math.max(...x), y0 = Math.min(...y), y1 = Math.max(...y);
  return { cx: (x0 + x1)/2, cy:(y0+y1)/2, w:Math.max(1.63,x1-x0+.75), h:Math.max(1.43,y1-y0+.72) };
}

function markInstances(group) {
  group.traverse(obj => {
    if (obj.isMesh) { obj.castShadow = true; obj.receiveShadow = true; }
  });
  return group;
}

export class JanusViewer {
  constructor(host) {
    this.host = host;
    this.renderer = new THREE.WebGLRenderer({antialias:true,alpha:true, powerPreference:'high-performance'});
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio,2));
    this.renderer.shadowMap.enabled = true;
    this.renderer.shadowMap.type = THREE.PCFShadowMap;
    this.renderer.toneMapping = THREE.NoToneMapping;
    this.renderer.outputColorSpace = THREE.SRGBColorSpace;
    this.renderer.domElement.setAttribute('aria-label','Simulation robot and test fixture');
    host.prepend(this.renderer.domElement);
    this.scene = new THREE.Scene();
    this.sensorBackground = new THREE.Color(0x1f8ff0);

    this.camera = new THREE.OrthographicCamera(-1, 1, 1, -1, .01, 40);
    this.sensor = new THREE.PerspectiveCamera(48, 1, .016, 20);
    this.controls = new OrbitControls(this.camera,this.renderer.domElement);
    this.controls.enableDamping = false;
    this.controls.zoomToCursor = true;
    this.controls.minZoom = .6;
    this.controls.maxZoom = 5;
    this.controls.minPolarAngle = .001;
    this.controls.maxPolarAngle = Math.PI/2 - .075;
    this.controls.addEventListener('change', () => { this.updateRuler(); this.render(); });
    const fill = new THREE.HemisphereLight(0xffffff,0xb9d3ee,1.5);
    this.key = new THREE.DirectionalLight(0xffffff, 1.75);
    this.key.castShadow = true;
    this.key.shadow.mapSize.set(2048,2048);
    this.key.shadow.camera.near = .18;
    this.key.shadow.camera.far = 14;
    this.key.shadow.normalBias = .009;
    this.key.shadow.bias = -.00015;
    this.scene.add(fill,this.key,this.key.target);
    this.materials = new Map();
    this.view = 'overview';
    this.traceVisible = true;
    this.propsVisible = true;
    this.sectionVisible = true;
    this.sectionWalls = [];
    this.onResize = new ResizeObserver(()=>this.resize());
    this.onResize.observe(host);
  }

  async load() {
    const loader = new GLTFLoader();
    const textureLoader = new THREE.TextureLoader();
    const [kit, decal] = await Promise.all([
      loader.loadAsync(new URL('./assets/caster-kit.glb', import.meta.url).href),
      textureLoader.loadAsync(new URL('./assets/dock-decal.png', import.meta.url).href),
    ]);
    this.kit = kit.scene;
    decal.colorSpace = THREE.SRGBColorSpace;
    decal.flipY = false;
    decal.magFilter = THREE.NearestFilter;
    this.decalMaterial = new THREE.MeshBasicMaterial({map: decal, toneMapped: false});
    this.repaint(this.kit);
    for (const name of ['ROBOT','CAMERA_HEAD','DOCK_STAND','PAYLOAD','QR_PRIMARY','QR_SECONDARY','PROP_CONE','PROP_RACK','PROP_PALLET','PROP_STACK','PROP_JACK']) {
      if (!this.kit.getObjectByName(name)) throw new Error('Model parçası bulunamadı: '+name);
    }
  }

  repaint(kit) {
    kit.traverse(part => {
      if (!part.isMesh || /^Published/.test(part.material.name)) return;
      const source = part.material;
      const override = paintByPart.find(([name]) => name.test(part.name))?.[1];
      const flat = override ?? paint[source.name];
      part.material = new THREE.MeshToonMaterial({
        name: source.name, gradientMap: steps, side: source.side,
        color: flat ?? source.color, map: flat === undefined ? source.map : null,
        transparent: source.transparent, opacity: source.opacity, depthWrite: source.depthWrite,
      });
    });
  }

  resize() {
    const width = this.host.clientWidth, height = this.host.clientHeight;
    if (!width || !height) return;
    // The canvas runs under the floating cards. Views are framed in the area they leave free.
    const css = getComputedStyle(this.host);
    const inset = side => parseFloat(css.getPropertyValue('--free-' + side)) || 0;
    const left = inset('left'), top = inset('top');
    this.free = {
      left, top,
      width: Math.max(120, width - left - inset('right')),
      height: Math.max(120, height - top - inset('bottom')),
    };
    this.aspect = this.free.width / this.free.height;
    this.controls.panSpeed = width / this.free.width;
    this.renderer.setSize(width,height,false);
    this.sensor.aspect = this.aspect;
    this.sensor.setViewOffset(this.free.width, this.free.height, -left, -top, width, height);
    this.updateFrustum();
    this.render();
  }

  updateFrustum() {
    const aspect = this.aspect || 1;
    const d = this.bounds;
    if (!d) return;
    const controlsMargin = this.host.clientWidth < 450 && !document.documentElement.dataset.embed ? 1.12 : 1;
    const span = this.view === 'top' ? Math.max(d.h+0.14,(d.w+0.12)/aspect) :
      Math.max(d.h*.58 + d.w*.37 + .46, (d.w*.84+d.h*.54+.25)/aspect)*1.06;
    const closeSpan = {robot: [.65, .73], caster: [.28, .32]}[this.view];
    const halfSpan = closeSpan ? Math.max(closeSpan[0], closeSpan[1] / aspect) / 2 : span * controlsMargin / 2;
    this.camera.top = halfSpan; this.camera.bottom = -halfSpan;
    this.camera.left = -halfSpan*aspect; this.camera.right = halfSpan*aspect;
    const {clientWidth: width, clientHeight: height} = this.host;
    if (width > 0 && height > 0 && this.free) {
      const free = this.free;
      const lift = this.view === 'caster' && free.height < 385 ? Math.min(32, (385 - free.height) * .85) : 0;
      this.camera.setViewOffset(free.width, free.height, -free.left, lift - free.top, width, height);
    }
    this.updateRuler();
  }

  updateRuler() {
    const label = this.host.querySelector('#scene-width');
    if (!label) return;
    const width = (this.camera.right - this.camera.left) / this.camera.zoom * this.host.clientWidth / (this.free?.width || this.host.clientWidth);
    label.textContent = this.view === 'sensor' ? (this.track?.media ? 'Recorded RGB' : 'Perspective') : width.toFixed(2) + ' m across';
  }

  aimLight() {
    const {cx,cy,w,h} = this.bounds;
    const close = this.view === 'caster';
    const target = close ? this.joints[0].getWorldPosition(new Vector3()) : xyz(cx,cy,0);
    const span = close ? .3 : Math.max(w,h)*1.2;
    this.key.target.position.copy(target);
    this.key.position.copy(target).add(xyz(-2.4,-3.1,5));
    Object.assign(this.key.shadow.camera,{left:-span,right:span,bottom:-span,top:span});
    this.key.shadow.camera.updateProjectionMatrix();
  }

  setView(view) {
    this.view = view;
    this.controls.enabled = view !== 'sensor';
    this.controls.enablePan = view !== 'robot' && view !== 'caster';
    this.controls.maxPolarAngle = Math.PI/2 - (view === 'caster' ? .02 : .075);
    this.scene.background = view === 'sensor' ? this.sensorBackground : null;
    if (this.casterGuide) {
      this.surroundings.visible = view !== 'caster';
      this.path.visible = this.traceVisible && view !== 'caster';
      this.casterGuide.visible = view === 'caster';
      for (const part of this.casterOccluders) part.visible = view !== 'caster';
    }
    this.applySection();
    for (const { print, originalMaterial } of this.markers || []) {
      if (print) print.material = view === 'sensor' ? originalMaterial : this.decalMaterial;
    }
    this.camera.zoom = 1;
    if (!this.bounds) return;
    this.aimLight();
    const {cx,cy,w,h} = this.bounds;
    this.controls.target.copy(xyz(cx, cy, .10));
    if (view === 'caster') {
      const yaw = this.robot.getWorldQuaternion(new Quaternion());
      this.joints[0].getWorldPosition(this.controls.target).addScaledVector(UP,-.023);
      const offset = xyz(-.30,-.235,.185).applyQuaternion(yaw);
      this.camera.position.copy(this.controls.target).add(offset);
      this.controls.enableRotate = true;
    } else if (view === 'robot') {
      this.controls.target.copy(this.robot.position).addScaledVector(UP,.075)
        .add(new Vector3(this.bodyShift,0,0).applyQuaternion(this.robot.quaternion));
      this.camera.position.copy(this.controls.target).add(xyz(-.59,-.72,.44));
      this.controls.enableRotate = true;
    } else if (view === 'top') {
      this.camera.position.copy(xyz(cx,cy-.001,4.4));
      this.camera.up.set(0,1,0);
      this.controls.enableRotate = false;
    } else {
      this.camera.position.copy(xyz(cx-w*.69,cy-h*.96,Math.max(w,h)*.95));
      this.camera.up.set(0,1,0);
      this.controls.enableRotate = true;
    }
    this.updateFrustum();
    this.setPanMode(view === 'top');
    this.controls.update();
    this.render();
  }

  zoom(increment) {
    const camera = this.camera;
    camera.zoom = THREE.MathUtils.clamp(
      camera.zoom * 1.25 ** increment, this.controls.minZoom, this.controls.maxZoom
    );
    camera.updateProjectionMatrix();
    this.updateRuler();
    this.controls.update();
    this.render();
  }

  setPanMode(active) {
    this.controls.mouseButtons.LEFT = active ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE;
    this.controls.touches.ONE = active ? THREE.TOUCH.PAN : THREE.TOUCH.ROTATE;
  }

  pan(x, y) {
    this.controls.pan(x, y);
  }

  material(name) {
    if (!this.materials.has(name)) {
      const mat = new THREE.MeshToonMaterial({color: color[name], gradientMap: steps});
      this.materials.set(name,mat);
    }
    return this.materials.get(name);
  }

  box(name, size, pos, style, parent=this.stage, rotation=[0,0,0]) {
    const [l,w,h] = size;
    const materials = style === 'concrete' ? Array.from({length:6},(_,i)=>this.material(i===2?'concrete':'slabEdge')) : this.material(style);
    const ob = new THREE.Mesh(new THREE.BoxGeometry(l,h,w),materials);
    ob.name = name;
    ob.position.copy(xyz(...pos));
    ob.quaternion.setFromAxisAngle(UP,rotation[2])
      .multiply(new Quaternion().setFromAxisAngle(LEFT,rotation[1]))
      .multiply(new Quaternion().setFromAxisAngle(FORWARD,rotation[0]));
    ob.receiveShadow = true;
    ob.castShadow = style !== 'concrete';
    ob.userData.localMesh = true;
    parent.add(ob);
    return ob;
  }

  shaft(name, radius, length, position, parent, lateral = false) {
    const axle = new THREE.Mesh(new THREE.CylinderGeometry(radius, radius, length, 32), this.material('axle'));
    axle.name = name;
    axle.position.copy(xyz(...position));
    if (lateral) axle.rotation.x = Math.PI / 2;
    axle.castShadow = axle.receiveShadow = true;
    axle.userData.localMesh = true;
    parent.add(axle);
  }

  copy(name,parent) {
    const group = markInstances(this.kit.getObjectByName(name).clone(true));
    parent.add(group);
    return group;
  }

  placeProp(name, pos, scale, yaw=0) {
    const obj = this.copy('PROP_'+name.toUpperCase(),this.props);
    obj.position.copy(xyz(...pos)); obj.scale.setScalar(scale); obj.rotation.y = yaw;
  }

  line(points, size, style, parent) {
    if (points.length < 2) return;
    const count = Math.max(2,points.length-1);
    const mesh = new THREE.Mesh(new THREE.TubeGeometry(new THREE.CatmullRomCurve3(points),count,size,5,false),this.material(style));
    mesh.userData.localMesh = true;
    parent.add(mesh);
  }

  ring(x,y,r,style,parent=this.stage) {
    const geom = new THREE.RingGeometry(r-.008,r,64);
    const mesh = new THREE.Mesh(geom,this.material(style));
    mesh.rotation.x=-Math.PI/2;
    mesh.position.copy(xyz(x,y,.005));
    mesh.userData.localMesh = true;
    parent.add(mesh);
  }

  setupCase(meta, track) {
    this.track = track;
    if (this.stage) {
      this.stage.traverse(obj => {
        if (obj.userData.localMesh && obj.geometry) obj.geometry.dispose();
        if (obj.userData.localMaterial) obj.material.dispose();
      });
      this.scene.remove(this.stage);
    }
    this.stage = new THREE.Group();
    this.stage.name='Case '+meta.id;
    this.scene.add(this.stage);
    this.props = new THREE.Group();
    this.path = new THREE.Group();
    this.stage.add(this.props,this.path);
    this.props.visible = this.propsVisible;
    this.path.visible = this.traceVisible;
    this.bounds = fit(track);
    const {cx,cy,w,h} = this.bounds;
    this.box('Concrete slab',[w,h,.078],[cx,cy,-.04],'concrete');
    this.box('Slab lower band',[w+.05,h+.05,.05],[cx,cy,-.065],'slabEdge');
    for (const side of [-1,1]) {
      this.box('Floor trim',[w*.87,.011,.001],[cx,cy+side*(h/2-.051),.001],'trim');
      for (let step=0;step<5;step++) {
        const xx=cx+(step-2)*w*.126;
        this.box('Scale notch',[.003,.035,.001],[xx,cy+side*(h/2-.069),.0012],'trim');
      }
    }

    const {setup} = track;
    if (setup.border !== null) {
      const width = cx+w/2-setup.border;
      if (width>0) this.box('High drag zone',[width,h-.06,.004],[setup.border+width/2,cy,0],'surface');
    } else if (setup.surface.includes('high')) {
      this.box('High drag surface',[w-.10,h-.10,.004],[cx,cy,0],'surface');
    }

    if (setup.profile.length) {
      const [y0,y1] = setup.profileWidth;
      const vertices=[],indices=[];
      for (const [x,z] of setup.profile) for (const y of [y0,y1]) vertices.push(x,z+.00015,-y);
      for (let i=0;i<setup.profile.length-1;i++) indices.push(i*2,i*2+2,i*2+3,i*2,i*2+3,i*2+1);
      const g=new THREE.BufferGeometry();
      g.setAttribute('position',new THREE.Float32BufferAttribute(vertices,3));g.setIndex(indices);g.computeVertexNormals();
      const model=new THREE.Mesh(g,this.material('terrain'));model.receiveShadow=true;model.userData.localMesh=true;this.stage.add(model);
    }

    this.actor = null;
    this.sectionWalls = [];
    for (const b of setup.boxes) {
      const panel=this.box(b.name,b.d,b.p,b.style,this.stage,b.r);
      if (b.style==='actor' && setup.actor.length) this.actor=panel;
      if (b.style==='guard') {
        const cap=this.box('Wall top aluminium cap',[b.d[0],b.d[1],.004],[0,0,0],'trim',panel);
        cap.position.set(0,b.d[2]/2-.001,0);
        if (b.name.includes('south') || b.name.includes('west')) {
          this.sectionWalls.push({panel,cap});
        }
      }
    }

    this.markers=[];
    for (const data of setup.markers) {
      const [x,y,z,a,type,width]=data;
      const stand=this.copy('DOCK_STAND',this.stage);
      stand.position.copy(xyz(x,y,0));stand.scale.set(.68,z/.31,.68);stand.rotation.y=a;
      const mark=this.copy(type==='distractor'?'QR_SECONDARY':'QR_PRIMARY',this.stage);
      mark.scale.setScalar(width);
      mark.position.copy(xyz(x-.003*Math.cos(a),y-.003*Math.sin(a),z));
      mark.rotation.y=a;
      const supportFront = (.018 * width - .003) / .68;
      const supportBack = .059;
      this.box('Placard support arm',[supportBack - supportFront,.17,.034],[(supportFront + supportBack) / 2,0,.31],'mast',stand);
      const print = type === 'distractor' ? null : mark.getObjectByName('QR_print');
      if (setup.markerTimeline) {
        const lateral = setup.markerTimeline.find(change => change[1] !== null)?.[1];
        if (lateral !== undefined) {
          const extension = lateral - y;
          this.box('Placard remount rail',[.030,.26 + Math.abs(extension)/.68,.030],
            [.038,extension/(2*.68),.31],'mast',stand);
        }
      }
      this.markers.push({data,mark,print,originalMaterial:print?.material});
    }

    for (const [x,y] of setup.targets) {
      this.ring(x,y,.154,'trim');
      this.box('Survey cross line',[.31,.005,.002],[x,y,.003],'trim');
      this.box('Survey cross line',[.005,.31,.002],[x,y,.003],'trim');
    }

    if (!setup.boxes.length) {
      this.placeProp('cone',[cx+w*.41,cy-h*.41,0],.29);
      this.placeProp('cone',[cx-w*.41,cy+h*.41,0],.29);
    }
    if (setup.markers.length || meta.id.startsWith('O')) this.placeProp('rack',[cx+w*.37,cy+h*.36,0],.36);
    const placements={
      M10:[['stack',-.32,.30,.32]], O01:[['pallet',-.32,.32,.31]],
      O06:[['stack',-.28,.26,.36],['jack',.06,.31,.31]],
      O07:[['pallet',-.35,.27,.32],['jack',.04,.34,.32]],
    };
    for (const [role,dx,dy,scale] of placements[meta.id]||[]) this.placeProp(role,[cx+dx*w,cy+dy*h,0],scale);

    this.robot=this.copy('ROBOT',this.stage);
    const front = setup.layout === 'front';
    const shift = this.bodyShift = front ? FRONT_BODY_SHIFT : 0;
    const pivotX = front ? setup.pivot : -.180;
    for (const part of this.robot.children) if (!/^(WHEEL_[LR]|CASTER_SWIVEL|Drive)/.test(part.name)) part.position.x += shift;
    this.robot.getObjectByName('CASTER_SWIVEL').position.x = pivotX;
    this.head=this.copy('CAMERA_HEAD',this.robot);
    this.head.position.copy(xyz(...setup.camera));
    this.head.rotation.y=setup.cameraYaw;
    const [cameraX,cameraY,cameraZ] = setup.camera;
    this.joints = ['CASTER_SWIVEL','WHEEL_L','WHEEL_R','CASTER_ROLL'].map(name => this.robot.getObjectByName(name));
    const [swivel] = this.joints;
    const flange = swivel.getObjectByName('Caster_bearing_flange');
    this.robot.attach(flange);
    for (const side of [-1,1]) {
      this.box('Drive mount gusset',[.071,.045,.036],[0,side*.151,.024],'edge',this.robot);
      this.shaft('Drive hub spacer',.021,.035,[0,side*.169,0],this.robot,true);
      this.shaft('Drive axle',.011,.054,[0,side*.166,0],this.robot,true);
    }
    const mount = this.box('Caster chassis mount',[.082,.080,.015],[pivotX,0,.020],'edge',this.robot);
    this.shaft('Caster swivel spindle',.015,.042,[0,0,-.008],swivel);
    this.shaft('Caster fork axle',.006,.041,[-.05,0,-.060],swivel,true);

    // The mast attaches to the cover and the sensor bracket without moving the optical datum.
    const bracketX = cameraX - .018 * Math.cos(setup.cameraYaw);
    const bracketY = cameraY - .018 * Math.sin(setup.cameraYaw);
    const baseX = THREE.MathUtils.clamp(bracketX,shift-.196,shift+.174);
    const baseY = THREE.MathUtils.clamp(bracketY,-.105,.105);
    const mastTop = cameraZ - .035;
    this.box('Camera bracket riser',[.019,.053,.014],[-.018,0,-.025],'mast',this.head);
    if (mastTop > .105) {
      this.box('Camera base plate',[.075,.066,.012],[baseX,baseY,.109],'edge',this.robot);
      const bottom = xyz(baseX,baseY,.111);
      const top = xyz(bracketX,bracketY,mastTop);
      const mast = this.box('Camera mast',[.024,.035,top.distanceTo(bottom) + .013],[0,0,0],'mast',this.robot);
      mast.position.copy(bottom).lerp(top,.5);
      mast.quaternion.setFromUnitVectors(UP,top.sub(bottom).normalize());
    }

    if (setup.payload) {
      const p=this.copy('PAYLOAD',this.robot);
      p.position.copy(xyz(-.01,0,.124));
    }

    this.setupCasterView(flange, mount);
    // The caster view shows the caster alone, so the rest of the fixture hides as one group.
    this.surroundings = new THREE.Group();
    this.surroundings.add(...this.stage.children.filter(part => part !== this.robot && part !== this.path));
    this.stage.add(this.surroundings);
    const raw=track.samples;
    const route=[xyz(raw[0][1],raw[0][2],Math.max(.006,raw[0][3]-.069))];
    for (const [,x,y,z] of raw) {
      const point=xyz(x,y,Math.max(.006,z-.069));
      if (route.at(-1).distanceToSquared(point)>.001**2) route.push(point);
    }
    if (route.length>1) {
      // Each segment follows the measured axle trace. A flat ribbon avoids rounding sharp turns.
      const vertices=[], indices=[], half=.006;
      for (let n=1;n<route.length;n++) {
        const a=route[n-1], b=route[n], side=b.clone().sub(a).setY(0).normalize().multiplyScalar(half);
        const at=vertices.length/3;
        for (const p of [a,b]) vertices.push(p.x-side.z,p.y,p.z+side.x, p.x+side.z,p.y,p.z-side.x);
        indices.push(at,at+2,at+1, at+1,at+2,at+3);
      }
      const g=new THREE.BufferGeometry();
      g.setAttribute('position',new THREE.Float32BufferAttribute(vertices,3));
      g.setIndex(indices);
      const m=new THREE.MeshBasicMaterial({color: color.path, side: THREE.DoubleSide});
      const ob=new THREE.Mesh(g,m);
      ob.userData.localMesh=true;
      ob.userData.localMaterial=true;
      this.path.add(ob);
    }
    this.ring(raw[0][1],raw[0][2],.055,'path',this.path);
    this.ring(raw.at(-1)[1],raw.at(-1)[2],.072,'path',this.path);
    this.setTime(0);
    this.setView(this.view);
  }

  setupCasterView(flange, mount) {
    const [swivel] = this.joints;
    const exposedParts = [swivel, flange, mount];
    this.casterOccluders = this.robot.children.filter(part => !exposedParts.includes(part));
    const guide = this.casterGuide = new THREE.Group();
    guide.name = 'Caster angle reference';
    guide.visible = false;
    // A dial on the floor under the swivel axis: fixed forward mark, rotating trail pointer.
    guide.position.copy(swivel.position).setY(-.066);
    this.robot.add(guide);
    const flat = (name, geometry, tint, parent = guide) => {
      const mesh = new THREE.Mesh(geometry.rotateX(-Math.PI / 2), new THREE.MeshBasicMaterial({color: tint}));
      mesh.name = name;
      mesh.userData.localMesh = true;
      mesh.userData.localMaterial = true;
      parent.add(mesh);
      return mesh;
    };
    const plate = new THREE.Mesh(new THREE.CylinderGeometry(.128,.128,.010,96),this.material('casterFloor'));
    plate.name = 'Swivel plate';
    plate.position.y = -.0055;
    plate.receiveShadow = true;
    plate.userData.localMesh = true;
    guide.add(plate);
    flat('Fixed swivel scale', new THREE.RingGeometry(.094, .097, 96), 0xb5cfea);
    flat('Chassis forward reference', new THREE.PlaneGeometry(.022, .006).translate(.0955, 0, .0004), 0x17171b);
    this.casterTrail = new THREE.Group();
    guide.add(this.casterTrail);
    flat('Rotating trail direction', new THREE.PlaneGeometry(.094, .004).translate(-.047, 0, .0006), 0xff5b3a, this.casterTrail);
    flat('Trail pointer end', new THREE.CircleGeometry(.007, 32).translate(-.0955, 0, .0008), 0xff5b3a, this.casterTrail);
    this.casterTrail.visible = this.track.jointSignals.includes('caster');
  }

  setSection(show) {
    this.sectionVisible=show;
    this.applySection();
    this.render();
  }

  applySection() {
    const enabled=this.sectionVisible && this.view==='overview';
    if (!this.wallSectionMaterial) {
      this.wallSectionMaterial=this.material('guard').clone();
      this.wallSectionMaterial.transparent=true;
      this.wallSectionMaterial.opacity=.26;
      this.wallSectionMaterial.depthWrite=false;
      this.wallCapSectionMaterial=this.material('trim').clone();
      this.wallCapSectionMaterial.transparent=true;
      this.wallCapSectionMaterial.opacity=.46;
      this.wallCapSectionMaterial.depthWrite=false;
    }
    for (const {panel,cap} of this.sectionWalls) {
      panel.material=enabled?this.wallSectionMaterial:this.material('guard');
      cap.material=enabled?this.wallCapSectionMaterial:this.material('trim');
      panel.castShadow=!enabled;
      cap.castShadow=!enabled;
    }
  }

  setTrace(show) {
    this.traceVisible=show;
    if (this.path) this.path.visible=show && this.view !== 'caster';
    this.render();
  }

  setProps(show) {
    this.propsVisible=show;
    if (this.props) this.props.visible=show;
    this.render();
  }

  setTime(t) {
    if (!this.robot) return;
    const p=sampleAt(this.track.samples,t);
    const [,x,y,z,yaw,steer,l,r,c,,pitch,roll] = p;
    const position = xyz(x,y,z);
    const followsCaster = this.view === 'caster' && this.casterGuide?.visible;
    const previousPivot = followsCaster ? this.joints[0].getWorldPosition(new Vector3()) : null;
    if (this.view === 'robot') {
      const delta = position.clone().sub(this.robot.position);
      this.controls.target.add(delta);
      this.camera.position.add(delta);
    }
    this.robot.position.copy(position);
    this.robot.quaternion.setFromAxisAngle(UP,yaw)
      .multiply(new Quaternion().setFromAxisAngle(LEFT,pitch))
      .multiply(new Quaternion().setFromAxisAngle(FORWARD,roll));
    this.joints[0].rotation.y=steer;
    this.joints[1].rotation.z=-l;this.joints[2].rotation.z=-r;this.joints[3].rotation.z=-c;
    this.casterTrail.rotation.y=steer;
    if (this.actor) {
      const q=sampleAt(this.track.setup.actor,t);
      if (q) this.actor.position.copy(xyz(q[1],q[2],q[3]));
    }
    if (this.track.setup.markerTimeline) {
      const markerShift = latestAt(this.track.setup.markerTimeline,t);
      for (const {data, mark} of this.markers) {
        const y = markerShift ? markerShift[1] : data[1];
        mark.visible = y !== null;
        if (y !== null) mark.position.z = -y + .003 * Math.sin(data[3]);
      }
    }
    this.robot.updateMatrixWorld(true);
    if (previousPivot) {
      const delta = this.joints[0].getWorldPosition(new Vector3()).sub(previousPivot);
      this.controls.target.add(delta);
      this.camera.position.add(delta);
      this.aimLight();
    }
    this.sensor.position.copy(this.head.getWorldPosition(ZERO.clone()));
    const direction=this.head.getWorldQuaternion(new Quaternion());
    this.sensor.up.copy(UP).applyQuaternion(direction);
    this.sensor.lookAt(FORWARD.clone().applyQuaternion(direction).add(this.sensor.position));
    this.render();
    return p;
  }

  render() {
    if (!this.stage || !this.aspect) return;
    this.renderer.render(this.scene,this.view==='sensor'?this.sensor:this.camera);
  }
}
