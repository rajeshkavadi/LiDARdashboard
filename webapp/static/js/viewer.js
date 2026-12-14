/* LiDAR viewer (Three.js r128): LIVE and GLOBAL MAP.
 *
 * LIVE mode keeps the original behaviour: one point cloud, one geometry, one
 * GPU buffer set, camera presets relative to the sensor origin.
 *
 * GLOBAL MAP mode draws the FAST-LIO2 map as independent spatial tiles.  The
 * backend sends only new points per tile, so buffers grow incrementally; GPU
 * memory is bounded by a configurable rendered-point budget.  A trajectory
 * line and a pose marker live in the same global frame.
 *
 * Live frame layout must match webapp/frame_hub.py:
 *   4s magic "LVP1" | u32 count | f64 stamp | u32 seq | u16 frameIdLen |
 *   2 pad | frameId (padded to 4) | count * (f32 x, y, z, intensity)
 *
 * Global-map / DEM message layouts are documented in webapp/protocol.py.
 */
(function (global) {
  'use strict';

  var MAGIC = 0x3150564c;       // "LVP1"
  var MAP_MAGIC = 0x314d564c;   // "LVM1"
  var HEADER_SIZE = 24;
  var POINT_BYTES = 16;
  var DEFAULT_CAPACITY = 300000;
  var RING_STEP = 5;
  var RING_COUNT = 8;
  var BASE_FOV = 72;
  var TOP_HALF = 6;
  var ZOOM_MIN_LIVE = 0.15;
  var ZOOM_MIN_MAP = 0.004;
  var ZOOM_MAX = 8;
  var MAP_MAX_TILES = 1600;
  var TRAJ_CAPACITY = 200000;
  // Point sizes: world-size (metres, attenuated) in every perspective view.
  // The TOP view uses an OrthographicCamera, where three.js r128 skips the
  // attenuation branch entirely, so the material size is interpreted as
  // PIXELS and 0.075/0.11 becomes the 1-pixel clamp -- which is why TOP looked
  // sparse.  TOP therefore uses a fixed, unattenuated pixel size instead; the
  // perspective views keep their original world-size points.
  var LIVE_POINT_SIZE = 0.075;
  var MAP_POINT_SIZE = 0.11;
  var TOP_LIVE_POINT_SIZE = 2.0;   // device pixels
  var TOP_MAP_POINT_SIZE = 2.0;    // device pixels

  var COLOR_STOPS = [
    [0.00, 0.15, 0.29, 0.86],
    [0.25, 0.13, 0.83, 0.93],
    [0.50, 0.13, 0.77, 0.37],
    [0.75, 0.92, 0.70, 0.03],
    [1.00, 0.94, 0.27, 0.27]
  ];

  var VIEWS = {
    front: { dir: [1, 0, 0], label: 'FRONT · +X' },
    back: { dir: [-1, 0, 0], label: 'BACK · −X' },
    left: { dir: [0, 1, 0], label: 'LEFT · +Y' },
    right: { dir: [0, -1, 0], label: 'RIGHT · −Y' }
  };

  function PointCloudViewer(canvas, options) {
    options = options || {};
    this.canvas = canvas;
    this.onStats = options.onStats || function () {};
    this.mode = 'front';
    this.displayMode = 'live';
    this.colorMode = 'height';
    this.maxPoints = 120000;
    this.mapMaxPoints = 1000000;
    this.active = true;
    this.capacity = DEFAULT_CAPACITY;
    this.drawn = 0;
    this.zMin = -2;
    this.zMax = 6;
    this.dMin = 0;
    this.dMax = 40;
    this._rangeReady = false;
    this._renderFrames = 0;
    this._renderWindowStart = performance.now();
    this._fps = 0;
    this._lastFrameAt = 0;
    this._frameSeq = 0;
    this._frameCount = 0;
    this.zoom = 1;
    this._zoomMin = ZOOM_MIN_LIVE;

    // Global map state
    this.mapTiles = {};
    this.mapDirty = {};
    this._mapDirtyAll = false;
    this.mapPointCount = 0;
    this.mapTruncated = false;
    this.mapZMin = Infinity;
    this.mapZMax = -Infinity;
    this.bounds = { minX: Infinity, maxX: -Infinity,
                    minY: Infinity, maxY: -Infinity };
    this._mapStride = 1;
    this._lastRecolor = 0;
    this.pose = null;
    this.trajectoryCount = 0;

    this._initScene();
    this._initBuffers(this.capacity);
    this._initMapScene();
    this._bind();
    this.setView('front');
    this._loop();
  }

  PointCloudViewer.prototype._initScene = function () {
    var width = this.canvas.clientWidth || 800;
    var height = this.canvas.clientHeight || 600;

    this.renderer = new THREE.WebGLRenderer({
      canvas: this.canvas,
      antialias: true,
      alpha: false,
      powerPreference: 'high-performance'
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(width, height, false);
    this.renderer.setClearColor(0x04070c, 1);

    this.scene = new THREE.Scene();

    this.camera = new THREE.PerspectiveCamera(BASE_FOV, width / height, 0.05, 2500);
    this.camera.up.set(0, 0, 1);
    this.viewCamera = this.camera;

    var half = TOP_HALF;
    this.topCamera = new THREE.OrthographicCamera(
      -half * (width / height), half * (width / height), half, -half, 0.1, 2500
    );
    this.topCamera.up.set(1, 0, 0);
    this.topCamera.position.set(0, 0, 120);
    this.topCamera.lookAt(0, 0, 0);
    this.topCamera.updateMatrixWorld();

    var grid = new THREE.GridHelper(120, 60, 0x274055, 0x14202e);
    grid.rotation.x = Math.PI / 2;
    grid.material.transparent = true;
    grid.material.opacity = 0.65;
    grid.material.depthWrite = false;
    this.scene.add(grid);

    this.axes = new THREE.AxesHelper(2.2);
    this.axes.material.depthTest = false;
    this.axes.renderOrder = 5;
    this.scene.add(this.axes);

    var origin = new THREE.Mesh(
      new THREE.SphereGeometry(0.1, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0xffc451 })
    );
    origin.renderOrder = 6;
    origin.material.depthTest = false;
    this.scene.add(origin);

    var ring = new THREE.Mesh(
      new THREE.RingGeometry(0.34, 0.4, 40),
      new THREE.MeshBasicMaterial({
        color: 0xffc451,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.55,
        depthWrite: false
      })
    );
    ring.rotation.x = -Math.PI / 2;
    this.scene.add(ring);

    this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.screenSpacePanning = true;
    this.controls.minDistance = 0.3;
    this.controls.maxDistance = 2000;
    this.controls.enabled = false;

    this._initRangeRings();
  };

  PointCloudViewer.prototype._initRangeRings = function () {
    var group = new THREE.Group();
    group.visible = false;
    this.ringLabels = [];

    for (var i = 1; i <= RING_COUNT; i++) {
      var radius = i * RING_STEP;
      var points = [];
      for (var a = 0; a <= 128; a++) {
        var theta = (a / 128) * Math.PI * 2;
        points.push(new THREE.Vector3(Math.cos(theta) * radius, Math.sin(theta) * radius, 0));
      }
      var line = new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineBasicMaterial({
          color: i % 2 ? 0x3d8fb5 : 0x22536b,
          transparent: true,
          opacity: 0.9,
          depthTest: false,
          depthWrite: false
        })
      );
      line.renderOrder = 3;
      group.add(line);
      var label = this._ringLabel(radius);
      group.add(label);
      this.ringLabels.push(label);
    }

    this.ranges = group;
    this.scene.add(group);
  };

  PointCloudViewer.prototype._ringLabel = function (radius) {
    var canvas = document.createElement('canvas');
    canvas.width = 128;
    canvas.height = 64;
    var ctx = canvas.getContext('2d');
    ctx.fillStyle = 'rgba(4, 7, 12, 0.72)';
    ctx.fillRect(4, 12, 120, 40);
    ctx.font = 'bold 32px Arial, sans-serif';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillStyle = '#6fd0ec';
    ctx.fillText(radius + ' m', 64, 33);

    var texture = new THREE.CanvasTexture(canvas);
    texture.minFilter = THREE.LinearFilter;
    var sprite = new THREE.Sprite(new THREE.SpriteMaterial({
      map: texture,
      transparent: true,
      depthTest: false,
      depthWrite: false
    }));
    var angle = Math.PI / 4;
    sprite.position.set(Math.cos(angle) * radius, Math.sin(angle) * radius, 0.05);
    sprite.scale.set(1.7, 0.85, 1);
    sprite.renderOrder = 4;
    return sprite;
  };

  PointCloudViewer.prototype._initBuffers = function (capacity) {
    this.capacity = capacity;
    if (this.points) {
      this.scene.remove(this.points);
      this.points.geometry.dispose();
      this.points.material.dispose();
    }

    this.positions = new Float32Array(capacity * 3);
    this.colors = new Float32Array(capacity * 3);

    var geometry = new THREE.BufferGeometry();
    this.positionAttr = new THREE.BufferAttribute(this.positions, 3);
    this.colorAttr = new THREE.BufferAttribute(this.colors, 3);
    this.positionAttr.setUsage(THREE.DynamicDrawUsage);
    this.colorAttr.setUsage(THREE.DynamicDrawUsage);
    geometry.setAttribute('position', this.positionAttr);
    geometry.setAttribute('color', this.colorAttr);
    geometry.setDrawRange(0, 0);

    var material = new THREE.PointsMaterial({
      size: LIVE_POINT_SIZE,
      sizeAttenuation: true,
      vertexColors: true,
      transparent: false,
      depthWrite: true
    });

    this.points = new THREE.Points(geometry, material);
    this.points.frustumCulled = false;
    this.points.renderOrder = 2;
    this.scene.add(this.points);
  };

  /* ------------------------- global map scene ------------------------- */

  PointCloudViewer.prototype._initMapScene = function () {
    this.mapGroup = new THREE.Group();
    this.mapGroup.visible = false;
    this.scene.add(this.mapGroup);

    this.mapMaterial = new THREE.PointsMaterial({
      size: MAP_POINT_SIZE,
      sizeAttenuation: true,
      vertexColors: true,
      transparent: false,
      depthWrite: true
    });

    // Reusable trajectory geometry with a fixed capacity; only the draw range
    // grows, so appending never reallocates GPU buffers.
    this.trajPositions = new Float32Array(TRAJ_CAPACITY * 3);
    var trajGeom = new THREE.BufferGeometry();
    this.trajAttr = new THREE.BufferAttribute(this.trajPositions, 3);
    this.trajAttr.setUsage(THREE.DynamicDrawUsage);
    trajGeom.setAttribute('position', this.trajAttr);
    trajGeom.setDrawRange(0, 0);
    this.trajectoryLine = new THREE.Line(
      trajGeom,
      new THREE.LineBasicMaterial({ color: 0xffc451, linewidth: 1 })
    );
    this.trajectoryLine.frustumCulled = false;
    this.trajectoryLine.renderOrder = 4;
    this.scene.add(this.trajectoryLine);

    this.sensorGroup = new THREE.Group();
    this.sensorGroup.visible = false;
    var marker = new THREE.Mesh(
      new THREE.SphereGeometry(0.22, 16, 12),
      new THREE.MeshBasicMaterial({ color: 0x35e0c0, depthTest: false })
    );
    marker.renderOrder = 8;
    this.sensorGroup.add(marker);
    var sAxes = new THREE.AxesHelper(2.4);
    sAxes.material.depthTest = false;
    sAxes.renderOrder = 7;
    this.sensorGroup.add(sAxes);
    var fov = new THREE.Mesh(
      new THREE.RingGeometry(1.2, 1.28, 48, 1, -Math.PI / 4, Math.PI / 2),
      new THREE.MeshBasicMaterial({
        color: 0x35e0c0, side: THREE.DoubleSide,
        transparent: true, opacity: 0.55, depthTest: false
      })
    );
    this.sensorGroup.add(fov);
    this.scene.add(this.sensorGroup);
  };

  PointCloudViewer.prototype._bind = function () {
    var self = this;
    this._onResize = function () { self.resize(); };
    window.addEventListener('resize', this._onResize);
    if (window.ResizeObserver) {
      this._observer = new ResizeObserver(this._onResize);
      this._observer.observe(this.canvas.parentElement || this.canvas);
    }
    this._onWheel = function (ev) { self._wheel(ev); };
    this.canvas.addEventListener('wheel', this._onWheel, { passive: false });
  };

  PointCloudViewer.prototype._wheel = function (ev) {
    if (!this.active || this.mode === 'free') return;
    ev.preventDefault();
    var delta = ev.deltaMode === 1 ? ev.deltaY * 16 : ev.deltaY;
    this._setZoom(this.zoom * Math.pow(1.0018, -delta));
  };

  PointCloudViewer.prototype._setZoom = function (zoom) {
    this.zoom = Math.min(ZOOM_MAX, Math.max(this._zoomMin, zoom));
    if (this.mode === 'top') {
      this.topCamera.zoom = this.zoom;
      this.topCamera.updateProjectionMatrix();
      var labels = this.ringLabels || [];
      for (var i = 0; i < labels.length; i++) {
        labels[i].scale.set(1.7 / this.zoom, 0.85 / this.zoom, 1);
      }
      return;
    }
    var fov = 2 * Math.atan(Math.tan(BASE_FOV * Math.PI / 360) / this.zoom) * 180 / Math.PI;
    this.camera.fov = Math.min(100, Math.max(6, fov));
    this.camera.updateProjectionMatrix();
  };

  PointCloudViewer.prototype.resize = function () {
    var width = this.canvas.clientWidth;
    var height = this.canvas.clientHeight;
    if (!width || !height) return;
    var aspect = width / height;
    this.camera.aspect = aspect;
    this.camera.updateProjectionMatrix();
    var half = TOP_HALF;
    this.topCamera.left = -half * aspect;
    this.topCamera.right = half * aspect;
    this.topCamera.top = half;
    this.topCamera.bottom = -half;
    this.topCamera.updateProjectionMatrix();
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(width, height, false);
  };

  PointCloudViewer.prototype.setActive = function (active) {
    this.active = active;
    if (active) {
      this.resize();
      this._renderWindowStart = performance.now();
      this._renderFrames = 0;
    }
  };

  /* --------------------------- camera presets --------------------------- */

  PointCloudViewer.prototype.setDisplayMode = function (mode) {
    this.displayMode = mode === 'global' ? 'global' : 'live';
    var global = this.displayMode === 'global';
    this.points.visible = !global;
    this.mapGroup.visible = global;
    this.sensorGroup.visible = global;
    this.ranges.visible = !global && this.mode === 'top';
    this._zoomMin = global ? ZOOM_MIN_MAP : ZOOM_MIN_LIVE;
    this.setView(this.mode);
  };

  // TOP is orthographic: three.js does not attenuate gl_PointSize there, so
  // the world-size material would render 1-pixel points.  Switch both point
  // materials to a fixed pixel size while TOP is active and restore the
  // original world-size/attenuation for every perspective view.
  PointCloudViewer.prototype._applyPointSizeForView = function () {
    var top = this.mode === 'top';
    this.points.material.size = top ? TOP_LIVE_POINT_SIZE : LIVE_POINT_SIZE;
    this.points.material.sizeAttenuation = !top;
    this.points.material.needsUpdate = true;
    this.mapMaterial.size = top ? TOP_MAP_POINT_SIZE : MAP_POINT_SIZE;
    this.mapMaterial.sizeAttenuation = !top;
    this.mapMaterial.needsUpdate = true;
  };

  PointCloudViewer.prototype.setView = function (mode) {
    this.mode = mode;
    this.ranges.visible = this.mode === 'top' && this.displayMode === 'live';
    this.camera.up.set(0, 0, 1);
    this._applyPointSizeForView();
    this._setZoom(1);

    if (mode === 'top') {
      this.controls.enabled = false;
      this.viewCamera = this.topCamera;
      if (this.displayMode === 'global' && this.pose) {
        this._fitTopToMap();
      }
      this._applyPoseCamera();
      return;
    }
    this.viewCamera = this.camera;

    if (mode === 'free') {
      var dir = new THREE.Vector3();
      this.camera.getWorldDirection(dir);
      var distance = 24;
      if (this.displayMode === 'global') {
        var centre = this._mapCentre();
        var radius = this._mapRadius();
        distance = Math.max(24, radius * 2.2);
        this.controls.target.copy(centre);
        this.camera.position.copy(centre).addScaledVector(dir, -distance);
      } else {
        this.camera.position.copy(dir).multiplyScalar(-distance);
        this.controls.target.set(0, 0, 0);
      }
      this.camera.up.set(0, 0, 1);
      this.controls.enabled = true;
      this.controls.update();
      this.camera.updateMatrixWorld();
      return;
    }

    this.controls.enabled = false;
    this.camera.position.set(0, 0, 0);
    var preset = VIEWS[mode] || VIEWS.front;
    this.camera.lookAt(preset.dir[0] * 10, preset.dir[1] * 10, preset.dir[2] * 10);
    this.camera.updateMatrixWorld();
    this._applyPoseCamera();
  };

  PointCloudViewer.prototype.setColorMode = function (mode) {
    this.colorMode = mode;
    this._rangeReady = false;
    this._recolorMap();
  };

  PointCloudViewer.prototype.setMaxPoints = function (limit) {
    this.maxPoints = limit;
  };

  PointCloudViewer.prototype.setMapMaxPoints = function (limit) {
    this.mapMaxPoints = limit;
    this._recolorMap();
  };

  /* ------------------------------ live data ----------------------------- */

  PointCloudViewer.prototype.applyFrame = function (buffer) {
    if (!buffer || buffer.byteLength < HEADER_SIZE) return false;
    var view = new DataView(buffer);
    if (view.getUint32(0, true) !== MAGIC) return false;

    var total = view.getUint32(4, true);
    var frameIdLen = view.getUint16(20, true);
    var dataOffset = HEADER_SIZE + ((frameIdLen + 3) & ~3);
    if (!total || dataOffset + total * POINT_BYTES > buffer.byteLength) return false;

    var src = new Float32Array(buffer, dataOffset, total * 4);
    var stride = this.maxPoints > 0 ? Math.ceil(total / this.maxPoints) : 1;
    var count = Math.ceil(total / stride);

    if (count > this.capacity) {
      this._initBuffers(Math.max(count, this.capacity * 2));
    }

    var dst = this.positions;
    var col = this.colors;

    if (this.colorMode !== 'intensity') {
      this._updateRange(src, total, stride);
    }

    var span = this.zMax - this.zMin;
    if (!(span > 0.001)) span = 0.001;
    var invSpan = 1 / span;
    var invDist = 1 / (this.dMax > 0.5 ? this.dMax : 1);
    var heightMode = this.colorMode === 'height';
    var distanceMode = this.colorMode === 'distance';

    for (var i = 0, s = 0; i < count; i++, s += stride) {
      var si = s * 4;
      var di = i * 3;
      dst[di] = src[si];
      dst[di + 1] = src[si + 1];
      dst[di + 2] = src[si + 2];

      var t;
      if (heightMode) {
        t = (src[si + 2] - this.zMin) * invSpan;
      } else if (distanceMode) {
        var dx = src[si];
        var dy = src[si + 1];
        var dz = src[si + 2];
        t = Math.sqrt(dx * dx + dy * dy + dz * dz) * invDist;
      } else {
        t = src[si + 3] / 255;
      }
      if (t < 0) t = 0; else if (t > 1) t = 1;
      this._ramp(t, col, di);
    }

    var geometry = this.points.geometry;
    this.positionAttr.updateRange.offset = 0;
    this.positionAttr.updateRange.count = count * 3;
    this.positionAttr.needsUpdate = true;
    this.colorAttr.updateRange.offset = 0;
    this.colorAttr.updateRange.count = count * 3;
    this.colorAttr.needsUpdate = true;
    geometry.setDrawRange(0, count);

    this.drawn = count;
    this._frameSeq = view.getUint32(16, true);
    this._frameCount += 1;
    this._lastFrameAt = performance.now();
    this._emitStats();
    return true;
  };

  PointCloudViewer.prototype._updateRange = function (src, total, stride) {
    var lo = Infinity;
    var hi = -Infinity;
    var hist = new Uint32Array(101);
    var valid = 0;
    for (var s = 0; s < total; s += stride) {
      var x = src[s * 4];
      var y = src[s * 4 + 1];
      var z = src[s * 4 + 2];
      if (!isFinite(z)) continue;
      if (z < lo) lo = z;
      if (z > hi) hi = z;
      var d = Math.sqrt(x * x + y * y + z * z);
      if (isFinite(d)) {
        valid += 1;
        if (d >= 100) hist[100] += 1;
        else hist[d | 0] += 1;
      }
    }
    if (!isFinite(lo) || !isFinite(hi)) return;

    var far = 0;
    if (valid) {
      var target = valid * 0.99;
      var acc = 0;
      for (var b = 0; b < hist.length; b++) {
        acc += hist[b];
        if (acc >= target) { far = b + 1; break; }
      }
    }

    if (!this._rangeReady) {
      this.zMin = lo;
      this.zMax = hi;
      this.dMax = Math.max(far, 5);
      this._rangeReady = true;
    } else {
      this.zMin += (lo - this.zMin) * 0.12;
      this.zMax += (hi - this.zMax) * 0.12;
      this.dMax += (Math.max(far, 5) - this.dMax) * 0.12;
    }
    if (this.zMax - this.zMin < 0.4) {
      var mid = (this.zMax + this.zMin) / 2;
      this.zMin = mid - 0.2;
      this.zMax = mid + 0.2;
    }
  };

  PointCloudViewer.prototype._ramp = function (t, out, i) {
    var k = 0;
    while (k < COLOR_STOPS.length - 2 && t > COLOR_STOPS[k + 1][0]) k++;
    var a = COLOR_STOPS[k];
    var b = COLOR_STOPS[k + 1];
    var f = (t - a[0]) / (b[0] - a[0]);
    out[i] = a[1] + (b[1] - a[1]) * f;
    out[i + 1] = a[2] + (b[2] - a[2]) * f;
    out[i + 2] = a[3] + (b[3] - a[3]) * f;
  };

  /* ----------------------------- global data ---------------------------- */

  PointCloudViewer.prototype.applyMapMessage = function (buffer) {
    if (!buffer || buffer.byteLength < 8) return false;
    var view = new DataView(buffer);
    if (view.getUint32(0, true) !== MAP_MAGIC) return false;
    var type = view.getUint8(4);
    if (type === 4) { this.resetMapView(); return true; }
    if (type === 1) return this._applyTile(view, buffer);
    if (type === 2) return this._applyTrajectory(view, buffer);
    if (type === 3) return this._applyPose(view);
    return false;
  };

  PointCloudViewer.prototype._applyTile = function (view, buffer) {
    var tx = view.getInt32(8, true);
    var ty = view.getInt32(12, true);
    var tz = view.getInt32(16, true);
    var count = view.getUint32(20, true);
    var offset = 24;
    if (!count || offset + count * POINT_BYTES > buffer.byteLength) return false;
    var src = new Float32Array(buffer, offset, count * 4);

    var key = tx + ',' + ty + ',' + tz;
    var tile = this.mapTiles[key];
    if (!tile) {
      if (Object.keys(this.mapTiles).length >= MAP_MAX_TILES) {
        this.mapTruncated = true;
        return false;
      }
      tile = {
        key: key, tx: tx, ty: ty, tz: tz,
        positions: new Float32Array(Math.max(1024, count) * 3),
        intensities: new Float32Array(Math.max(1024, count)),
        count: 0,
        renderedCount: 0,
        stride: this._mapStrideFor(),
        pointsMesh: null
      };
      this.mapTiles[key] = tile;
    }
    if (tile.count + count > tile.intensities.length) {
      var capacity = tile.intensities.length;
      while (capacity < tile.count + count) capacity *= 2;
      var positions = new Float32Array(capacity * 3);
      var intensities = new Float32Array(capacity);
      positions.set(tile.positions.subarray(0, tile.count * 3));
      intensities.set(tile.intensities.subarray(0, tile.count));
      tile.positions = positions;
      tile.intensities = intensities;
    }

    for (var i = 0; i < count; i++) {
      var si = i * 4;
      var di = (tile.count + i) * 3;
      var x = src[si], y = src[si + 1], z = src[si + 2];
      tile.positions[di] = x;
      tile.positions[di + 1] = y;
      tile.positions[di + 2] = z;
      tile.intensities[tile.count + i] = src[si + 3];
      if (z < this.mapZMin) this.mapZMin = z;
      if (z > this.mapZMax) this.mapZMax = z;
      if (x < this.bounds.minX) this.bounds.minX = x;
      if (x > this.bounds.maxX) this.bounds.maxX = x;
      if (y < this.bounds.minY) this.bounds.minY = y;
      if (y > this.bounds.maxY) this.bounds.maxY = y;
    }
    var oldCount = tile.count;
    tile.count += count;
    this.mapPointCount += count;
    this._appendTilePoints(tile, oldCount, count);
    this._maybeRecolor();
    return true;
  };

  PointCloudViewer.prototype._mapStrideFor = function () {
    if (!this.mapMaxPoints || this.mapMaxPoints <= 0) return 1;
    return Math.max(1, Math.ceil(this.mapPointCount / this.mapMaxPoints));
  };

  PointCloudViewer.prototype._ensureTileGeometry = function (tile, needed) {
    if (tile.pointsMesh && tile.geometryCapacity >= needed) return false;
    var capacity = tile.geometryCapacity || 1024;
    while (capacity < needed) capacity *= 2;
    var positions = new Float32Array(capacity * 3);
    var colors = new Float32Array(capacity * 3);
    if (tile.positionsOut) {
      positions.set(tile.positionsOut.subarray(0, tile.renderedCount * 3));
      colors.set(tile.colorsOut.subarray(0, tile.renderedCount * 3));
    }
    var geometry = new THREE.BufferGeometry();
    var positionAttr = new THREE.BufferAttribute(positions, 3);
    var colorAttr = new THREE.BufferAttribute(colors, 3);
    positionAttr.setUsage(THREE.DynamicDrawUsage);
    colorAttr.setUsage(THREE.DynamicDrawUsage);
    geometry.setAttribute('position', positionAttr);
    geometry.setAttribute('color', colorAttr);
    if (tile.pointsMesh) {
      this.mapGroup.remove(tile.pointsMesh);
      tile.pointsMesh.geometry.dispose();
    }
    tile.pointsMesh = new THREE.Points(geometry, this.mapMaterial);
    tile.pointsMesh.frustumCulled = false;
    this.mapGroup.add(tile.pointsMesh);
    tile.geometryCapacity = capacity;
    tile.positionsOut = positions;
    tile.colorsOut = colors;
    tile.positionAttr = positionAttr;
    tile.colorAttr = colorAttr;
    return true;
  };

  PointCloudViewer.prototype._pointColor = function (tile, index, out, oi, invSpan, radius) {
    var si = index * 3;
    var x = tile.positions[si];
    var y = tile.positions[si + 1];
    var z = tile.positions[si + 2];
    var t;
    if (this.colorMode === 'height') {
      t = (z - this.mapZMin) * invSpan;
    } else if (this.colorMode === 'distance') {
      t = Math.sqrt(x * x + y * y + z * z) / radius;
    } else {
      t = tile.intensities[index] / 255;
    }
    if (t < 0) t = 0; else if (t > 1) t = 1;
    this._ramp(t, out, oi);
  };

  /** Append only the new voxel points to this tile's GPU buffers. */
  PointCloudViewer.prototype._appendTilePoints = function (tile, rawStart, count) {
    var stride = this._mapStrideFor();
    if (tile.stride !== stride) {
      // Decimation changed: rebuild the whole tile from raw data lazily.
      tile.stride = stride;
      this.mapDirty[tile.key] = true;
      return;
    }
    if (this.mapDirty[tile.key]) return; // a full refresh will include these

    var renderedAdd = 0;
    for (var j = 0; j < count; j++) {
      if ((rawStart + j) % stride === 0) renderedAdd += 1;
    }
    if (!renderedAdd) return;
    var needed = tile.renderedCount + renderedAdd;
    var reallocated = this._ensureTileGeometry(tile, needed);

    var span = this.mapZMax - this.mapZMin;
    if (!(span > 0.001)) span = 0.001;
    var invSpan = 1 / span;
    var radius = Math.max(this._mapRadius(), 1);
    var startRendered = tile.renderedCount;
    for (var k = 0; k < count; k++) {
      var index = rawStart + k;
      if (index % stride !== 0) continue;
      var di = tile.renderedCount * 3;
      var si = index * 3;
      tile.positionsOut[di] = tile.positions[si];
      tile.positionsOut[di + 1] = tile.positions[si + 1];
      tile.positionsOut[di + 2] = tile.positions[si + 2];
      this._pointColor(tile, index, tile.colorsOut, di, invSpan, radius);
      tile.renderedCount += 1;
    }

    var uploadOffset = reallocated ? 0 : startRendered * 3;
    var uploadCount = reallocated ? tile.renderedCount * 3 : renderedAdd * 3;
    tile.positionAttr.updateRange.offset = uploadOffset;
    tile.positionAttr.updateRange.count = uploadCount;
    tile.positionAttr.needsUpdate = true;
    tile.colorAttr.updateRange.offset = uploadOffset;
    tile.colorAttr.updateRange.count = uploadCount;
    tile.colorAttr.needsUpdate = true;
    tile.pointsMesh.geometry.setDrawRange(0, tile.renderedCount);
  };

  /** Full tile rebuild used when decimation or the colour ramp changes. */
  PointCloudViewer.prototype._refreshTile = function (tile) {
    var stride = this._mapStrideFor();
    var count = Math.ceil(tile.count / stride);
    if (count <= 0) return;
    this._ensureTileGeometry(tile, count);
    var span = this.mapZMax - this.mapZMin;
    if (!(span > 0.001)) span = 0.001;
    var invSpan = 1 / span;
    var radius = Math.max(this._mapRadius(), 1);

    for (var i = 0, s = 0; i < count; i++, s += stride) {
      var di = i * 3;
      var si = s * 3;
      tile.positionsOut[di] = tile.positions[si];
      tile.positionsOut[di + 1] = tile.positions[si + 1];
      tile.positionsOut[di + 2] = tile.positions[si + 2];
      this._pointColor(tile, s, tile.colorsOut, di, invSpan, radius);
    }
    tile.renderedCount = count;
    tile.stride = stride;
    tile.positionAttr.updateRange.offset = 0;
    tile.positionAttr.updateRange.count = count * 3;
    tile.positionAttr.needsUpdate = true;
    tile.colorAttr.updateRange.offset = 0;
    tile.colorAttr.updateRange.count = count * 3;
    tile.colorAttr.needsUpdate = true;
    tile.pointsMesh.geometry.setDrawRange(0, count);
  };

  PointCloudViewer.prototype._processMapDirty = function (limit) {
    if (this._mapDirtyAll) {
      this._mapDirtyAll = false;
      for (var key in this.mapTiles) {
        if (this.mapTiles.hasOwnProperty(key)) this.mapDirty[key] = true;
      }
    }
    var keys = Object.keys(this.mapDirty);
    for (var i = 0; i < keys.length && i < limit; i++) {
      var tileKey = keys[i];
      if (this.mapTiles[tileKey]) this._refreshTile(this.mapTiles[tileKey]);
      delete this.mapDirty[tileKey];
    }
  };

  PointCloudViewer.prototype._maybeRecolor = function () {
    var stride = this._mapStrideFor();
    if (stride !== this._mapStride) {
      this._mapStride = stride;
      this._recolorMap();
      return;
    }
    // Recolour all tiles when the height range drifts enough to make the
    // colour ramp misleading, at most once every two seconds.
    var now = performance.now();
    var span = this.mapZMax - this.mapZMin;
    var reference = this._colorRefSpan || 0;
    if (!reference) {
      this._colorRefSpan = span;
      this._colorRefMin = this.mapZMin;
      return;
    }
    if (Math.abs(span - reference) > Math.max(2, reference * 0.2) &&
        now - this._lastRecolor > 2000) {
      this._colorRefSpan = span;
      this._colorRefMin = this.mapZMin;
      this._lastRecolor = now;
      this._recolorMap();
    }
  };

  PointCloudViewer.prototype._recolorMap = function () {
    this._mapDirtyAll = true;
    this._processMapDirty(2000);
  };

  PointCloudViewer.prototype._applyTrajectory = function (view, buffer) {
    var start = view.getUint32(8, true);
    var count = view.getUint32(12, true);
    var offset = 16;
    if (start + count > TRAJ_CAPACITY) return false;
    if (offset + count * 24 > buffer.byteLength) return false;
    var src = new DataView(buffer, offset, count * 24);
    for (var i = 0; i < count; i++) {
      var di = (start + i) * 3;
      this.trajPositions[di] = src.getFloat64(i * 24, true);
      this.trajPositions[di + 1] = src.getFloat64(i * 24 + 8, true);
      this.trajPositions[di + 2] = src.getFloat64(i * 24 + 16, true);
    }
    this.trajectoryCount = Math.min(TRAJ_CAPACITY, Math.max(this.trajectoryCount, start + count));
    this.trajAttr.updateRange.offset = 0;
    this.trajAttr.updateRange.count = this.trajectoryCount * 3;
    this.trajAttr.needsUpdate = true;
    this.trajectoryLine.geometry.setDrawRange(0, this.trajectoryCount);
    return true;
  };

  PointCloudViewer.prototype._applyPose = function (view) {
    var values = [];
    for (var i = 0; i < 8; i++) values.push(view.getFloat64(8 + i * 8, true));
    this.pose = {
      stamp: values[0],
      x: values[1], y: values[2], z: values[3],
      qx: values[4], qy: values[5], qz: values[6], qw: values[7]
    };
    this.sensorGroup.position.set(this.pose.x, this.pose.y, this.pose.z);
    this.sensorGroup.quaternion.set(
      this.pose.qx, this.pose.qy, this.pose.qz, this.pose.qw);
    this.sensorGroup.visible = this.displayMode === 'global';
    this._applyPoseCamera();
    return true;
  };

  PointCloudViewer.prototype._applyPoseCamera = function () {
    if (this.displayMode !== 'global' || !this.pose || this.mode === 'free') return;
    var pose = this.pose;
    var position = new THREE.Vector3(pose.x, pose.y, pose.z);
    var quaternion = new THREE.Quaternion(pose.qx, pose.qy, pose.qz, pose.qw);
    var up = new THREE.Vector3(0, 0, 1).applyQuaternion(quaternion);

    if (this.mode === 'top') {
      var forward = new THREE.Vector3(1, 0, 0).applyQuaternion(quaternion);
      forward.z = 0;
      if (forward.lengthSq() < 1e-6) forward.set(1, 0, 0);
      forward.normalize();
      this.topCamera.up.copy(forward);
      this.topCamera.position.set(pose.x, pose.y, pose.z + 900);
      this.topCamera.lookAt(pose.x, pose.y, pose.z);
      this.topCamera.updateMatrixWorld();
      return;
    }

    var preset = VIEWS[this.mode] || VIEWS.front;
    var direction = new THREE.Vector3(
      preset.dir[0], preset.dir[1], preset.dir[2]).applyQuaternion(quaternion);
    this.camera.up.copy(up);
    this.camera.position.copy(position);
    this.camera.lookAt(position.clone().addScaledVector(direction, 10));
    this.camera.updateMatrixWorld();
  };

  PointCloudViewer.prototype._mapCentre = function () {
    if (this.pose) {
      return new THREE.Vector3(this.pose.x, this.pose.y, this.pose.z);
    }
    if (!isFinite(this.bounds.minX)) return new THREE.Vector3(0, 0, 0);
    return new THREE.Vector3(
      (this.bounds.minX + this.bounds.maxX) / 2,
      (this.bounds.minY + this.bounds.maxY) / 2,
      0);
  };

  PointCloudViewer.prototype._mapRadius = function () {
    if (!isFinite(this.bounds.minX)) return 10;
    var dx = this.bounds.maxX - this.bounds.minX;
    var dy = this.bounds.maxY - this.bounds.minY;
    return Math.max(5, Math.sqrt(dx * dx + dy * dy) / 2);
  };

  PointCloudViewer.prototype._fitTopToMap = function () {
    var radius = this._mapRadius();
    var zoom = TOP_HALF / Math.max(radius * 1.1, TOP_HALF);
    this._setZoom(Math.max(this._zoomMin, Math.min(1, zoom)));
  };

  PointCloudViewer.prototype.resetMapView = function () {
    for (var key in this.mapTiles) {
      if (!this.mapTiles.hasOwnProperty(key)) continue;
      var mesh = this.mapTiles[key].pointsMesh;
      if (mesh) {
        this.mapGroup.remove(mesh);
        mesh.geometry.dispose();
      }
    }
    this.mapTiles = {};
    this.mapDirty = {};
    this._mapDirtyAll = false;
    this.mapPointCount = 0;
    this.mapTruncated = false;
    this.mapZMin = Infinity;
    this.mapZMax = -Infinity;
    this.bounds = { minX: Infinity, maxX: -Infinity,
                    minY: Infinity, maxY: -Infinity };
    this._mapStride = 1;
    this._colorRefSpan = 0;
    this.pose = null;
    this.trajectoryCount = 0;
    this.trajAttr.updateRange.offset = 0;
    this.trajAttr.updateRange.count = 0;
    this.trajAttr.needsUpdate = true;
    this.trajectoryLine.geometry.setDrawRange(0, 0);
    this.sensorGroup.visible = false;
  };

  PointCloudViewer.prototype.mapStats = function () {
    return {
      points: this.mapPointCount,
      tiles: Object.keys(this.mapTiles).length,
      trajectory: this.trajectoryCount,
      truncated: this.mapTruncated
    };
  };

  /* ------------------------------ rendering ----------------------------- */

  PointCloudViewer.prototype._emitStats = function () {
    this.onStats({
      fps: this._fps,
      drawn: this.drawn,
      zMin: this.zMin,
      zMax: this.zMax,
      frames: this._frameCount,
      seq: this._frameSeq,
      age: this._lastFrameAt ? (performance.now() - this._lastFrameAt) / 1000 : null
    });
  };

  PointCloudViewer.prototype._loop = function () {
    var self = this;
    function tick() {
      requestAnimationFrame(tick);
      if (!self.active) return;

      if (self.controls.enabled) self.controls.update();
      self._processMapDirty(8);
      self.renderer.render(self.scene, self.viewCamera);

      self._renderFrames += 1;
      var now = performance.now();
      var elapsed = now - self._renderWindowStart;
      if (elapsed >= 1000) {
        self._fps = (self._renderFrames * 1000) / elapsed;
        self._renderFrames = 0;
        self._renderWindowStart = now;
        self._emitStats();
      }
    }
    requestAnimationFrame(tick);
  };

  global.PointCloudViewer = PointCloudViewer;
})(window);
