/* Incremental DSM surface viewer (Three.js r128).
 *
 * The DSM service sends a full grid once and then dirty rectangles.  Terrain
 * is drawn as 32x32-cell block meshes: only blocks touched by a patch are
 * rebuilt, so the visualization stays independent of the full raster size.
 *
 * No-data cells (NaN or the nodata sentinel) never produce geometry, and a
 * quad spanning an elevation step larger than MAJOR_STEP is skipped so a ghost
 * outlier cannot stretch a triangle across the surface.
 *
 * Message layout: see webapp/protocol.py ("LVD1").
 */
(function (global) {
  'use strict';

  var DEM_MAGIC = 0x3144564c; // "LVD1"
  var HEADER_SIZE = 56;      // envelope (8) + fixed DEM header (48)
  var BLOCK = 32;
  var MAX_BLOCKS = 4096;
  // Largest elevation difference (m) a rendered quad may bridge.
  var DEFAULT_MAX_STEP = 1.5;

  var COLOR_STOPS = [
    [0.00, 0.15, 0.29, 0.86],
    [0.25, 0.13, 0.83, 0.93],
    [0.50, 0.13, 0.77, 0.37],
    [0.75, 0.92, 0.70, 0.03],
    [1.00, 0.94, 0.27, 0.27]
  ];

  function DemViewer(canvas, options) {
    options = options || {};
    this.canvas = canvas;
    this.onStats = options.onStats || function () {};
    this.active = false;
    this.width = 0;
    this.height = 0;
    this.originX = 0;
    this.originY = 0;
    this.resolution = 0.5;
    this.nodata = -9999;
    this.maxStep = options.maxStep > 0 ? options.maxStep : DEFAULT_MAX_STEP;
    this.heights = null;
    this.stats = {};
    this.blocks = {};
    this.dirty = {};
    this.userMoved = false;
    this._fitted = false;
    this._renderFrames = 0;
    this._renderWindowStart = performance.now();

    this._init();
    this._loop();
  }

  DemViewer.prototype._init = function () {
    var width = this.canvas.clientWidth || 800;
    var height = this.canvas.clientHeight || 600;
    this.renderer = new THREE.WebGLRenderer({
      canvas: this.canvas, antialias: true, alpha: false
    });
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(width, height, false);
    this.renderer.setClearColor(0x04070c, 1);

    this.scene = new THREE.Scene();
    this.camera = new THREE.PerspectiveCamera(55, width / height, 0.05, 5000);
    this.camera.up.set(0, 0, 1);
    this.camera.position.set(25, -35, 28);
    this.camera.lookAt(0, 0, 0);

    this.scene.add(new THREE.HemisphereLight(0xbcd7ff, 0x101820, 0.85));
    var sun = new THREE.DirectionalLight(0xffffff, 0.75);
    sun.position.set(-60, -90, 120);
    this.scene.add(sun);

    var grid = new THREE.GridHelper(200, 100, 0x21364b, 0x14202e);
    grid.rotation.x = Math.PI / 2;
    grid.material.transparent = true;
    grid.material.opacity = 0.5;
    grid.material.depthWrite = false;
    this.scene.add(grid);
    this.grid = grid;

    this.axes = new THREE.AxesHelper(5);
    this.scene.add(this.axes);

    this.terrain = new THREE.Group();
    this.scene.add(this.terrain);

    this.controls = new THREE.OrbitControls(this.camera, this.renderer.domElement);
    this.controls.enableDamping = true;
    this.controls.dampingFactor = 0.08;
    this.controls.screenSpacePanning = true;
    this.controls.minDistance = 1;
    this.controls.maxDistance = 3000;
    this.controls.target.set(0, 0, 0);
    var self = this;
    this.controls.addEventListener('start', function () { self.userMoved = true; });

    window.addEventListener('resize', function () { self.resize(); });
    if (window.ResizeObserver) {
      this._observer = new ResizeObserver(function () { self.resize(); });
      this._observer.observe(this.canvas.parentElement || this.canvas);
    }
  };

  DemViewer.prototype.setActive = function (active) {
    this.active = active;
    if (active) {
      this.resize();
      this._renderFrames = 0;
      this._renderWindowStart = performance.now();
    }
  };

  DemViewer.prototype.resize = function () {
    var width = this.canvas.clientWidth;
    var height = this.canvas.clientHeight;
    if (!width || !height) return;
    this.camera.aspect = width / height;
    this.camera.updateProjectionMatrix();
    this.renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    this.renderer.setSize(width, height, false);
  };

  DemViewer.prototype.applyMessage = function (buffer) {
    if (!buffer || buffer.byteLength < 8) return false;
    var view = new DataView(buffer);
    if (view.getUint32(0, true) !== DEM_MAGIC) return false;
    var type = view.getUint8(4);
    if (type === 3) { this.reset(); return true; }
    if (buffer.byteLength < HEADER_SIZE) return false;

    var originX = view.getFloat64(8, true);
    var originY = view.getFloat64(16, true);
    var resolution = view.getFloat32(24, true);
    var gridWidth = view.getUint32(28, true);
    var gridHeight = view.getUint32(32, true);
    var x0 = view.getUint32(36, true);
    var y0 = view.getUint32(40, true);
    var w = view.getUint32(44, true);
    var h = view.getUint32(48, true);
    this.nodata = view.getFloat32(52, true);
    if (!w || !h || !gridWidth || !gridHeight) return false;
    if (HEADER_SIZE + w * h * 4 > buffer.byteLength) return false;
    var values = new Float32Array(buffer, HEADER_SIZE, w * h);

    if (type === 2) {
      this.width = gridWidth;
      this.height = gridHeight;
      this.originX = originX;
      this.originY = originY;
      this.resolution = resolution;
      this.heights = new Float32Array(this.width * this.height);
      this._fillNaN(this.heights);
      this._clearBlocks();
      this._markAllDirty();
    } else if (type === 1) {
      if (this.width !== gridWidth || this.height !== gridHeight ||
          !this.heights) return false;
      this.originX = originX;
      this.originY = originY;
      this.resolution = resolution;
    } else {
      return false;
    }

    if (x0 + w > this.width || y0 + h > this.height) return false;
    var nodata = this.nodata;
    for (var r = 0; r < h; r++) {
      var dst = (y0 + r) * this.width + x0;
      var src = r * w;
      for (var c = 0; c < w; c++) {
        var z = values[src + c];
        // A no-data sentinel is not an elevation: store NaN so no geometry
        // is built for that cell.
        this.heights[dst + c] = (z === nodata) ? NaN : z;
      }
    }
    this._markDirty(x0, y0, w, h);
    if (!this._fitted) this._fit();
    this._emitStats();
    return true;
  };

  DemViewer.prototype._fillNaN = function (array) {
    for (var i = 0; i < array.length; i++) array[i] = NaN;
  };

  DemViewer.prototype._markAllDirty = function () {
    var bxMax = Math.ceil(this.width / BLOCK);
    var byMax = Math.ceil(this.height / BLOCK);
    for (var by = 0; by < byMax; by++) {
      for (var bx = 0; bx < bxMax; bx++) {
        this.dirty[bx + ',' + by] = true;
      }
    }
    this._initialDirty = true;
  };

  DemViewer.prototype._markDirty = function (x0, y0, w, h) {
    // One-cell margin: triangles use the neighbouring cell, so a block on the
    // patch border must be rebuilt as well.
    var x1 = Math.max(0, x0 - 1);
    var y1 = Math.max(0, y0 - 1);
    var x2 = Math.min(this.width - 1, x0 + w);
    var y2 = Math.min(this.height - 1, y0 + h);
    var bxMax = Math.floor(x2 / BLOCK);
    var byMax = Math.floor(y2 / BLOCK);
    var bxMin = Math.floor(x1 / BLOCK);
    var byMin = Math.floor(y1 / BLOCK);
    for (var by = byMin; by <= byMax; by++) {
      for (var bx = bxMin; bx <= bxMax; bx++) {
        this.dirty[bx + ',' + by] = true;
      }
    }
  };

  DemViewer.prototype.reset = function () {
    this.heights = null;
    this.width = 0;
    this.height = 0;
    this._clearBlocks();
    this._fitted = false;
    this.userMoved = false;
    this._emitStats();
  };

  DemViewer.prototype._clearBlocks = function () {
    for (var key in this.blocks) {
      if (!this.blocks.hasOwnProperty(key)) continue;
      var mesh = this.blocks[key];
      this.terrain.remove(mesh);
      mesh.geometry.dispose();
      mesh.material.dispose();
    }
    this.blocks = {};
    this.dirty = {};
  };

  DemViewer.prototype._range = function () {
    var lo = Infinity;
    var hi = -Infinity;
    if (this.heights) {
      for (var i = 0; i < this.heights.length; i++) {
        var z = this.heights[i];
        if (!isFinite(z)) continue;
        if (z < lo) lo = z;
        if (z > hi) hi = z;
      }
    }
    if (!isFinite(lo) || !isFinite(hi)) {
      lo = this.stats.min_elevation;
      hi = this.stats.max_elevation;
    }
    if (!isFinite(lo) || !isFinite(hi)) return null;
    if (hi - lo < 0.01) { hi = lo + 0.01; }
    return { min: lo, max: hi };
  };

  DemViewer.prototype._buildBlock = function (bx, by) {
    var key = bx + ',' + by;
    var range = this._range();
    if (!range || !this.heights) return;
    var positions = [];
    var colors = [];
    var c0 = bx * BLOCK;
    var r0 = by * BLOCK;
    var c1 = Math.min(this.width - 1, c0 + BLOCK);
    var r1 = Math.min(this.height - 1, r0 + BLOCK);
    var res = this.resolution;
    var invSpan = 1 / (range.max - range.min);

    var maxStep = this.maxStep;

    function addCell(r, c) {
      var z00 = this.heights[r * this.width + c];
      var z10 = this.heights[r * this.width + c + 1];
      var z01 = this.heights[(r + 1) * this.width + c];
      var z11 = this.heights[(r + 1) * this.width + c + 1];
      if (!isFinite(z00) || !isFinite(z10) || !isFinite(z01) || !isFinite(z11)) return;
      // Do not bridge a cliff (or a stray outlier) with a stretched triangle.
      if (Math.abs(z00 - z11) > maxStep || Math.abs(z10 - z01) > maxStep ||
          Math.abs(z00 - z10) > maxStep || Math.abs(z00 - z01) > maxStep ||
          Math.abs(z11 - z10) > maxStep || Math.abs(z11 - z01) > maxStep) return;
      var x0 = this.originX + (c + 0.5) * res;
      var x1 = this.originX + (c + 1.5) * res;
      var y0 = this.originY + (r + 0.5) * res;
      var y1 = this.originY + (r + 1.5) * res;
      var quad = [
        [x0, y0, z00], [x1, y0, z10], [x1, y1, z11],
        [x0, y0, z00], [x1, y1, z11], [x0, y1, z01]
      ];
      for (var q = 0; q < quad.length; q++) {
        var p = quad[q];
        positions.push(p[0], p[1], p[2]);
        var t = (p[2] - range.min) * invSpan;
        if (t < 0) t = 0; else if (t > 1) t = 1;
        var color = [0, 0, 0];
        this._ramp(t, color, 0);
        colors.push(color[0], color[1], color[2]);
      }
    }

    for (var r = r0; r < r1; r++) {
      for (var c = c0; c < c1; c++) {
        addCell.call(this, r, c);
      }
    }

    if (this.blocks[key]) {
      this.terrain.remove(this.blocks[key]);
      this.blocks[key].geometry.dispose();
      this.blocks[key].material.dispose();
      delete this.blocks[key];
    }
    if (!positions.length) return;
    if (Object.keys(this.blocks).length >= MAX_BLOCKS) return;

    var geometry = new THREE.BufferGeometry();
    geometry.setAttribute('position',
      new THREE.BufferAttribute(new Float32Array(positions), 3));
    geometry.setAttribute('color',
      new THREE.BufferAttribute(new Float32Array(colors), 3));
    geometry.computeVertexNormals();
    var material = new THREE.MeshLambertMaterial({
      vertexColors: true,
      side: THREE.DoubleSide
    });
    var mesh = new THREE.Mesh(geometry, material);
    this.terrain.add(mesh);
    this.blocks[key] = mesh;
  };

  DemViewer.prototype._processDirty = function (limit) {
    var keys = Object.keys(this.dirty);
    if (!keys.length) return;
    var budget = this._initialDirty ? Math.min(limit * 4, keys.length) : limit;
    for (var i = 0; i < keys.length && i < budget; i++) {
      var key = keys[i];
      var parts = key.split(',');
      this._buildBlock(parseInt(parts[0], 10), parseInt(parts[1], 10));
      delete this.dirty[key];
    }
    this._initialDirty = Object.keys(this.dirty).length > 0;
  };

  DemViewer.prototype._ramp = function (t, out, i) {
    var k = 0;
    while (k < COLOR_STOPS.length - 2 && t > COLOR_STOPS[k + 1][0]) k++;
    var a = COLOR_STOPS[k];
    var b = COLOR_STOPS[k + 1];
    var f = (t - a[0]) / (b[0] - a[0]);
    out[i] = a[1] + (b[1] - a[1]) * f;
    out[i + 1] = a[2] + (b[2] - a[2]) * f;
    out[i + 2] = a[3] + (b[3] - a[3]) * f;
  };

  DemViewer.prototype._fit = function () {
    if (!this.width || !this.height) return;
    var cx = this.originX + this.width * this.resolution / 2;
    var cy = this.originY + this.height * this.resolution / 2;
    var range = this._range();
    var cz = range ? (range.min + range.max) / 2 : 0;
    var extent = Math.max(this.width * this.resolution,
                          this.height * this.resolution, 10);
    this.controls.target.set(cx, cy, cz);
    this.camera.position.set(cx + extent * 0.55, cy - extent * 0.85, cz + extent * 0.6);
    this.camera.up.set(0, 0, 1);
    this.camera.lookAt(cx, cy, cz);
    this.controls.update();
    this._fitted = true;
  };

  DemViewer.prototype.setStats = function (stats) {
    this.stats = stats || {};
    if (this._fitted && this.heights && !this.userMoved) {
      // Keep a growing DEM roughly framed until the user takes over.
      var extent = Math.max(this.width * this.resolution,
                            this.height * this.resolution, 10);
      var targetDistance = this.camera.position.distanceTo(this.controls.target);
      if (extent > targetDistance * 2.5) this._fit();
    }
  };

  DemViewer.prototype.getRange = function () {
    return this._range();
  };

  DemViewer.prototype._emitStats = function () {
    var range = this._range();
    this.onStats({
      min: range ? range.min : null,
      max: range ? range.max : null,
      cells: this.heights ? this.width * this.height : 0,
      resolution: this.resolution
    });
  };

  DemViewer.prototype._loop = function () {
    var self = this;
    function tick() {
      requestAnimationFrame(tick);
      if (!self.active) return;
      self._processDirty(8);
      self.controls.update();
      self.renderer.render(self.scene, self.camera);
      self._renderFrames += 1;
      var now = performance.now();
      if (now - self._renderWindowStart >= 1000) {
        self._renderFrames = 0;
        self._renderWindowStart = now;
      }
    }
    requestAnimationFrame(tick);
  };

  global.DemViewer = DemViewer;
})(window);
