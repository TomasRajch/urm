import {
    AxesHelper,
    AmbientLight,
    DirectionalLight,
    Fog,
    Quaternion,
    Matrix4,
    Object3D,
    Scene,
    Vector3,
    PerspectiveCamera,
    PointLight,
    WebGLRenderer,
    PMREMGenerator,
    Color
} from './threejs/three.module.min.js';

import { GLTFLoader } from './threejs/jsm/loaders/GLTFLoader.js';
import { OrbitControls } from './threejs/jsm/controls/OrbitControls.js';
import { RoomEnvironment } from './threejs/jsm/environments/RoomEnvironment.js';
import {DRACOLoader} from './threejs/jsm/loaders/DRACOLoader.js';
import Stats from './threejs/jsm/libs/stats.module.js';

const tmpMatrix4 = new Matrix4();
const tmpVector3 = new Vector3();

function isString(x) {

    return Object.prototype.toString.call(x) === "[object String]"
}

/**
* SVG component which add the js canvas on top of the floating SVG rectangle
* The following components should use this one as a base
*
*/
class Canvas3D extends REX.UI.SVG.HTMLComponent {
    constructor(svgElem, args) {
        super(svgElem, args);

        // Initialize options (set defaults)
        this.options.showAxisHelper = this.utils.parseBoolean(this.utils.check(this.options.showAxisHelper, true));
        this.options.backgroundColor = this.options.backgroundColor || "#BBBBBB"; // Default is transparent
        // Novy HMI designer uklada barvu jako ##RRGGBBAA
        // takze se extrahuje pouze RGB
        if(typeof this.options.backgroundColor == "string" && this.options.backgroundColor.length == 9){
            this.options.backgroundColor = this.options.backgroundColor.substring(0,7);
        }        
        this.options.path3D = this.options.x3dPath || this.options.path3D;
        this.options.printScene = this.utils.parseBoolean(this.utils.check(this.options.printScene, false));
        this.options.defaultTargetDistance = this.utils.check(this.options.defaultTargetDistance, 1.5);

        this.gltf = null;
        this.scene = null;
        this.namedNodes = {};
        this.renderer = null;
        this.camera = null;

        this.progressDiv = document.createElement('div');
        this.progressDiv.style.bottom = 0;
        this.progressDiv.style.width = "0%";
        this.progressDiv.style.height = "2px";
        this.progressDiv.style.display = "block";
        this.progressDiv.style.backgroundColor = "var(--theme-gradient-secondary,#06BB9)";
        this.progressDiv.style.zIndex = 100;
        this.progressDiv.style.position = 'absolute';
        this.div.appendChild(this.progressDiv);

        // Vykresleni DPS

        // this.stats = new Stats();
        // this.stats.dom.style.position = 'absolute';
        // this.stats.dom.style.right = '0px';
        // this.stats.dom.style.bottom = '0px';
        // this.div.appendChild(this.stats.dom);

        this.initScene();
    }

    initScene() {
        // -----------------------------------------------------------------------------------------------------------------
        //                                           Scene initialization
        // -----------------------------------------------------------------------------------------------------------------

        // // Configure and create Draco decoder.
		let dracoLoader = new DRACOLoader();
		dracoLoader.setDecoderPath( '/hmi/3D/threejs/jsm/libs/draco/' );
		// dracoLoader.setDecoderConfig( { type: 'js' } ); // (Optional) Override detection of WASM support.

        this.gltfLoader = new GLTFLoader();
        this.gltfLoader.setDRACOLoader(dracoLoader);
        this.scene = new Scene();
        // For js inspector plugin
        window.scene = this.scene;

        this.gltf = null;
        this.namedNodes = {}; // List of named nodes in for animation
        this.camera = new PerspectiveCamera(45, window.innerWidth / window.innerHeight, 0.1, 2000);
        this.camera.position.set(0, 5, 10);

        this.activeViewpoint = null;

        // Tohle musi byt definovano pred controls, protoze ty pozerou vsechny eventy od mysi a tapnuti
        let mylatesttap;
        let onClick = () => {
            let now = new Date().getTime();
            let timesince = now - mylatesttap;
            if ((timesince < 500) && (timesince > 50)) { // Double click or tap
                this.resetActiveViewpoint();
            }
            mylatesttap = new Date().getTime();
        };
        this.div.addEventListener('touchstart', onClick);
        this.div.addEventListener('click', onClick);

        this.controls = new OrbitControls(this.camera, this.div);



        // Jakmile se prestane hybat s kamerou, zapapatuj si transformaci
        // kamery vuci poloze bodu ve svetovych souradnicich a zaroven transformuj stred otaceni
        this.controls.addEventListener('change', () => { this.saveCameraTransform() });
        this.controls.addEventListener('end', () => { this.saveCameraTransform() });

        // Lights
        // this.scene.add(new AmbientLight(0xcccccc));

        // White directional light at half intensity shining from the top.
        const directionalLight = new DirectionalLight(0xffffff, 0.5);
        // scene.add(directionalLight);

        this.pointLight = new PointLight(/*Math.random() * 0xffffff*/ 0xffffff, 3);
        this.pointLight.position.copy(this.camera.position);
        this.pointLight.rotation.copy(this.camera.rotation);
        this.scene.add(this.pointLight);

        this.renderer = new WebGLRenderer({
            antialias: true,
            alpha: true
        });

        // Nastaveni svetel od prostředí
        const environment = new RoomEnvironment();
        const pmremGenerator = new PMREMGenerator( this.renderer );        
        this.scene.background = new Color(this.options.backgroundColor);
        this.scene.environment = pmremGenerator.fromScene( environment ).texture;
        environment.dispose();

        //this.renderer.setClearColor( '#FF0000', 0.5);

        if (this.options.backgroundColor) {
            this.renderer.setClearColor(this.options.backgroundColor, 1);
        }
        else {
            this.renderer.setClearColor('#000000', 0);
        }


        let axesHelpers = new AxesHelper(5);
        //axisHelpers.rotation.x = Math.PI/2;
        axesHelpers.visible = this.options.showAxisHelper;
        this.scene.add(axesHelpers);

        this.scene.fog = new Fog(this. options.backgroundColor, 5, 10);

        if (this.options.path3D) {
            this.gltfLoader.load(this.options.path3D, (gltf) => {
                this.gltf = gltf;
                gltf.viewpoints = {};
                gltf.cameras.forEach(camera => {
                    if (camera.userData.name) {
                        gltf.viewpoints[camera.userData.name] = camera;
                    }
                });
                this.scene.add(this.gltf.scene);
                this._postLoadScene(this.gltf);
                if (this.options.printScene) {
                    this.printScene(this.gltf.scene);
                }
                this.namedNodes = this.loadNamedNodes();
                this._refreshRexItems();
                this.log.info(this.options.path3D + ' loaded!');
                this.progressDiv.style.display = "none";
                this.emit('loaded', this.gltf);
            }, (progress) => {
                let w = Math.round((progress.loaded / progress.total) * 1000) / 10;
                this.progressDiv.style.width = `${w}%`;
            });
        }

        this.div.appendChild(this.renderer.domElement);

        // Main rendering loop
        let animate = () => {
            requestAnimationFrame(animate);
            // this.controls.update(); // required if controls.enableDamping = true, or if controls.autoRotate = true
            // this.stats.update(); // Vykresleni DPS
            this.render();
        }

        // -----------------------------------------------------------------------------------------------------------------
        //                                           Handle events
        // -----------------------------------------------------------------------------------------------------------------

        this.on('updatePosition', function (pos) {
            let w = pos.width;
            let h = pos.height;
            this.camera.aspect = w / h;
            this.camera.updateProjectionMatrix();
            this.renderer.setSize(w, h);
        });

        // -----------------------------------------------------------------------------------------------------------------
        //                                           Finish initialization
        // -----------------------------------------------------------------------------------------------------------------


        this.updatePosition();
        // Start animation loop
        animate();
    }

    render() {
        this.pointLight.position.copy(this.camera.position);
        this.pointLight.rotation.copy(this.camera.rotation);
        this.renderer.render(this.scene, this.camera);
    }

    // Vrati transformace polohy kamery a stredu otaceni kamery do vychozich souradnic
    _resetViewpoint(viewpoint) {
        if (viewpoint) {
            // Resest transformace camery vuci viepointu
            viewpoint.userData.cameraMatrix.identity();
            // Inverzni transformace polohy viepointu
            tmpMatrix4.copy(viewpoint.userData.matrixWorld0);
            tmpMatrix4.invert();
            // Absolutni souradnice controls target
            tmpVector3.copy(viewpoint.userData.controlsTarget0);
            // Vypocet transformace z polohy viepointu na polohu controls target
            tmpVector3.applyMatrix4(tmpMatrix4);
            viewpoint.userData.controlsTarget.copy(tmpVector3);
        }
    }


    _traverseScene(scene, callback) {
        this._traverseNode(scene, 0, callback);
    }

    _traverseNode(node, level, callback) {
        callback(node, level);
        for (let i = 0; i < node.children.length; i++) {
            this._traverseNode(node.children[i], level + 1, callback);
        }
    }
    _refreshRexItems() {
        for (let item of Object.values(this.items)) {
            item.emit('read', item);
            item.emit('change', item);
        }
    }

    /**
     * Return list of nodes with ID
     * @returns {{} - list of nodes}
     */
    loadNamedNodes() {
        if (!this.scene) {
            return {};
        }
        const namedNodes = {};
        this._traverseScene(this.scene, function (node, level) {
            if (node.name) {
                namedNodes[node.name] = node;
            }
        });
        return namedNodes;
    }

    /**
    * Traverse all scene nodes and print it to the console
    * @param scene Scene
    */
    printScene(scene) {
        this._traverseScene(scene, (node, level) => {
            let marker = '-';
            let ident = '';
            for (let i = 0; i < level; i++) {
                ident += marker;
            }
            if (node.name) {
                console.log(ident + node.name);
                this.log.debug(ident + node.name);
            } else {
                console.log(ident);
            }
        });
    }

    /**
    * General transformation function. It transform the selected node according to the
    * givem Matrix4
    * @param nodeName - Name of the node from namedNodes list
    * @param matrix4 - Matrix4 transformation matrix
    */
    transformNode(nodeName, matrix4) {
        if (this.gltf) { // Only when scene is ready
            let object3D = this.namedNodes[nodeName];
            if (object3D) {
                if (!object3D.userData.initialized) {
                    object3D.matrixAutoUpdate = false;
                    // Save default transformation
                    object3D.userData.matrix = object3D.matrix.clone();
                    object3D.userData.initialized = true;
                }
                // Transform default matrix according to the new transformation
                object3D.matrix.multiplyMatrices(object3D.userData.matrix, matrix4);
            }
            else {
                this.log.error('Node: ' + nodeName + ' does not exist!');
            }
            this.updateCameraTransform();
        }
    }

    _postLoadScene(gltf) {
        /** Add additional object to the scene */
        gltf.scene.updateMatrixWorld(true);

        // Edit viewpoints
        for (let viewpoint of Object.values(gltf.viewpoints)) {
            if (!viewpoint.userData.cameraMatrix) {
                viewpoint.userData.cameraMatrix = new Matrix4();
            }
            if (!viewpoint.userData.controlsTarget) {
                viewpoint.userData.controlsTarget = new Vector3();
            }
            if (!viewpoint.userData.controlsTarget0) {
                viewpoint.userData.controlsTarget0 = new Vector3();
                let vpDir = new Vector3();
                let quaternion = new Quaternion();
                viewpoint.getWorldQuaternion(quaternion);
                // Kamera standartne kouka po ose -z
                vpDir.set(0, 0, -this.options.defaultTargetDistance).applyQuaternion(quaternion);
                let vpPos = new Vector3();
                viewpoint.getWorldPosition(vpPos);
                vpPos.add(vpDir);
                viewpoint.userData.controlsTarget0.copy(vpPos);
            }
            if (!viewpoint.userData.matrixWorld0) {
                viewpoint.userData.matrixWorld0 = viewpoint.matrixWorld.clone();
            }

            // // Debug
            // let geometry = new SphereGeometry( 0.05, 32, 32 );
            // let material = new MeshBasicMaterial( {color: Math.floor(Math.random()*16777215)} );
            // let sphere = new Mesh( geometry, material );
            // this.scene.add( sphere );
            // viewpoint.userData.sphere = sphere;

            this._resetViewpoint(viewpoint);
        }
        /**
       * Reset position to the default position of the active viewpoint
       */
    }

    resetActiveViewpoint() {
        if (this.activeViewpoint) {
            this._resetViewpoint(this.activeViewpoint);
        }
        this.updateCameraTransform();
    }

    // Ulozi aktualni polohu kamery a stredu otaceni vzhledem k aktualni poloze viewpointu
    saveCameraTransform() {
        if (this.activeViewpoint) {
            this.camera.updateMatrixWorld(true);

            // Matice transformace z polohy camery na polohu objektu
            tmpMatrix4.copy(this.activeViewpoint.matrixWorld);
            tmpMatrix4.invert();
            this.activeViewpoint.userData.cameraMatrix.multiplyMatrices(tmpMatrix4, this.camera.matrixWorld);

            // Vektor zmeny polohy ze souradnic viewpointu do souradnic control target
            tmpVector3.copy(this.controls.target);
            tmpVector3.applyMatrix4(tmpMatrix4);
            this.activeViewpoint.userData.controlsTarget.copy(tmpVector3);
        }
    }

    /**
       * Presune kameru a pozici targetu pro OrbitalCotrol
       * @param {bool} matrixWorldUpdated - If true the worldMatrixes were updated before
       */
    updateCameraTransform(matrixWorldUpdated) {
        if (!matrixWorldUpdated) {
            this.scene.updateMatrixWorld(true);
        }
        if (this.activeViewpoint) {
            let viewpoint = this.activeViewpoint;
            // Reset current camera transformation
            this.camera.matrix.identity().decompose(this.camera.position, this.camera.quaternion, this.camera.scale);

            this.camera.applyMatrix4(viewpoint.userData.cameraMatrix);
            this.camera.applyMatrix4(viewpoint.matrixWorld);

            if (this.controls.enabled) {
                this.controls.target.copy(viewpoint.userData.controlsTarget);
                this.controls.target.applyMatrix4(viewpoint.matrixWorld);
                this.controls.update();
            }
        }
    }

    changeViewpoint(name) {
        if (this.gltf && this.gltf.viewpoints) { // Only when scene is ready
            if (Number.isInteger(name)) {
                name = Object.keys(this.gltf.viewpoints)[Number(name)] || "";
            }
            let viewpoint = this.gltf.viewpoints[name];
            if (viewpoint) {

                // Zalohujeme pozici kamery v aktivnim viewpointu
                this.saveCameraTransform();

                if (typeof viewpoint.fov !== 'undefined') {
                    this.camera.fov = viewpoint.fov;
                }
                if (typeof viewpoint.near !== 'undefined') {
                    this.camera.near = viewpoint.near;
                }
                if (typeof viewpoint.far !== 'undefined') {
                    this.camera.far = viewpoint.far;
                }
                this.camera.updateProjectionMatrix();
                this.activeViewpoint = viewpoint;
                this.updateCameraTransform(true);
            } else {
                this.log.debug('Viewpoint ' + name + ' not in the list.');
            }
        }
    }

    /**
       * Change default OrbitalControl target for viewpoint defined by ID
       * @param {string} id - id of the Viewpoint
       * @param {*} target - THREE Vector3 or Object3D
       */
    setDefaultViewpointTarget(id, target) {
        if (this.gltf && this.gltf.viewpoints) { // Only when scene is ready
            if (Number.isInteger(id)) {
                id = Object.keys(this.gltf.viewpoints)[Number(id)] || "";
            }
            let viewpoint = this.gltf.viewpoints[id];
            if (!viewpoint) {
                this.log.warn('Viewpoint ' + id + ' not in the list.');
                return;
            }

            if (isString(target)) {
                let obj = this.namedNodes[target];
                if (obj) {
                    // Copy world position of the object
                    viewpoint.userData.controlsTarget0.set(
                        obj.matrixWorld.elements[12],
                        obj.matrixWorld.elements[13],
                        obj.matrixWorld.elements[14]
                    );

                } else {
                    this.log.warn('Target named node ' + id + ' is not defined.');
                }
            }
            else if (target instanceof Vector3) {
                viewpoint.userData.controlsTarget0.copy(target);
            } else if (target instanceof Object3D) {
                // Copy world position of the object
                viewpoint.userData.controlsTarget0.set(
                    target.matrixWorld.elements[12],
                    target.matrixWorld.elements[13],
                    target.matrixWorld.elements[14]
                );
            } else if (Array.isArray(target) && target.length === 3) {
                viewpoint.userData.controlsTarget0 = new Vector3(target[0], target[1], target[2]);
            } else {
                this.log.warn('Target ' + target + ' for viewpoint ' + id + ' is not valid.');
            }
            this._resetViewpoint(viewpoint);
            if (this.activeViewpoint === viewpoint) {
                this.updateCameraTransform();
            }
        }
    }
}

export default Canvas3D;
