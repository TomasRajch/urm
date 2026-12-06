import Canvas3D from './Canvas3D.js';
import * as THREE from './threejs/three.module.min.js';
import ThreeMeshUI from './threejs/three-mesh-ui.module.min.js';

let tempMatrix4 = new THREE.Matrix4();
let tempMatrix4rot = new THREE.Matrix4();
let tempEuler = new THREE.Euler();
let tempVector3 = new THREE.Vector3();

// !!!zmenit nazev instance podle modelu robotu - stejny jako nazev souboru - i na konci!!!
class StaubliTX40 extends Canvas3D {
    constructor(svgElem, args) {
        super(svgElem, args);
        // Initialize options (set defaults)

        // Vypnu svetlo co sviti ve smeru kamery
        this.pointLight.visible = false;

        // !!!zmenit nazvy pro ramena!!!
        this.items.Q1.on('change', (itm) => {
            this.rotateZ('TX40_Link1', itm.getValue());
        });
        this.items.Q2.on('change', (itm) => {
            this.rotateZ('TX40_Link2', itm.getValue());
        });
        this.items.Q3.on('change', (itm) => {
            this.rotateZ('TX40_Link3', itm.getValue());
        });
        this.items.Q4.on('change', (itm) => {
            this.rotateZ('TX40_Link4', itm.getValue());
        });
        this.items.Q5.on('change', (itm) => {
            this.rotateZ('TX40_Link5', itm.getValue());
        });
        this.items.Q6.on('change', (itm) => {
            this.rotateZ('TX40_Link6', itm.getValue());
        });


        /* 
                // Tranformace ve vice osach naraz
        // !!!zmenit nazev tranformovane casti v prislusne funkci!!!
                this.items.RX.on('change', (itm) => {
                    this.transformRobotBase();
                });
                this.items.RY.on('change', (itm) => {
                    this.transformRobotBase();
                });
                this.items.RZ.on('change', (itm) => {
                    this.transformRobotBase();
                });
        
                this.items.X.on('change', (itm) => {
                    this.transformRobotBase();
                });
                this.items.Y.on('change', (itm) => {
                    this.transformRobotBase();
                });
                this.items.Z.on('change', (itm) => {
                    this.transformRobotBase();
                });
         */

        // Prepinani viditelnosti jednotlivych soucasti
        if (this.items.Switch_vis) {
            this.items.Switch_vis.on('change', (itm) => {
                try {
                    // !!!zmenit nazev soucasti!!!
                    this.namedNodes['Laser'].visible = (itm.getValue() == 1);
                } catch (err) {
                    // nameNodes se inicializuji pozdeji    
                }
            });
        }

        this.on('loaded', () => {
            // Nastaveni defaultniho bodu rotace pro kameru
            // ('Kamera', 'Bod')
            // !!!zmenit nazev kamery a ev. bodu!!!            
            this.setDefaultViewpointTarget('Camera', 'TX40_Link2');  // Kolem bodu urceneho souradnicemi
            this.transformTrajectory();
        });

        if (this.items.viewPoint) {
            this.items.viewPoint.on('change', (itm) => {
                // Vypnuti OrbitControls pro komkretni kameru
                // !!!zmenit nazev kamery!!!                  
                if (itm.getValue() == 'Camera_Fix') {
                    this.controls.enabled = false;
                }
                else {
                    this.controls.enabled = true;
                }
                this.changeViewpoint(itm.getValue());
            });
        }
        else {
            // Nastaveni deafultni kamery 
            this.on('loaded', () => {
                // !!!zmenit nazev kamery!!!                 
                this.changeViewpoint('Camera');
            });
        }

        // -----------------------------------------------------------------------------------------------------------------
        //                                           Insert text field
        // -----------------------------------------------------------------------------------------------------------------

        /* 
        // Zobrazeni boxu s textem - definovane strukturou v "texts.json"
        //   ['n',"Ukazkovy text\nDruhy radek",[Tr.mat.polohy 4*4],"NazevReferencnihoObjektu"],
        //   Orientace textboxu: text v rovine XY, X - smer textu
         try {
            fetch("../hmi/texts.json").then((response) => response.json()).then((textArr) => {
                for (let text of textArr) {
                    let container = new ThreeMeshUI.Block({
                        width: 0.15,
                        height: 0.1,
                        padding: 0.0,
                        borderRadius: 0.01,
                        borderWidth: 0.002,
                        borderOpacity: 1,
                        borderColor: new THREE.Color( 0xffffff ),
                        textAlign: 'center',
                        justifyContent: 'center',
                        fontFamily: '../hmi/fonts/Roboto-msdf.json',
                        fontTexture: '../hmi/fonts/Roboto-msdf.png'
                    });
                    let color = new THREE.Color(0xffffff);
                    container.add(
                        new ThreeMeshUI.Text({
                            content: text[1],
                            offset: 0.001, // Vzdalenost mezi textem a textboxem (asi [mm])
                            fontSize: 0.02,
                            fontColor: color
                        })
                    );
                    tempMatrix4.set(...text[2]);
                    container.position.setFromMatrixPosition(tempMatrix4)
                    container.rotation.setFromRotationMatrix(tempMatrix4);
                    this.on('loaded', function () {
                        let TextBoxViz = this.namedNodes[text[3]];
                        TextBoxViz.add(container);
                    });
                    //this.scene.add(container);
                }
            });
        }
        catch (e) {
            console.log("Texts array not loaded");
        }
        */
    }

    render() {
        ThreeMeshUI.update();
        super.render();
    }


    // Rotate according to the X or Y or Z axis
    rotateX(node, angle) {
        this.transformNode(node
            , tempMatrix4.makeRotationFromEuler(tempEuler.set(angle / 180 * Math.PI, 0, 0)));
    }
    rotateY(node, angle) {
        this.transformNode(node
            , tempMatrix4.makeRotationFromEuler(tempEuler.set(0, angle / 180 * Math.PI, 0)));
    }
    rotateZ(node, angle) {
        this.transformNode(node
            , tempMatrix4.makeRotationFromEuler(tempEuler.set(0, 0, angle / 180 * Math.PI)));
    }

    // Translate according to the Z axis
    translateZ(node, distance) {
        this.transformNode(node
            , tempMatrix4.makeTranslation(0, 0, distance));
    }

    transformTrajectory() {
        tempMatrix4rot.makeRotationFromEuler(tempEuler.set(30 / 180 * Math.PI, 0 / 180 * Math.PI, -60 / 180 * Math.PI, 'ZYX'));
        tempMatrix4.makeTranslation(tempVector3.set(0.3, 0.25, 0.025));
        tempMatrix4.multiply(tempMatrix4rot);
        // !!!zmenit nazev dilu!!!
        this.transformNode('Trajektorie', tempMatrix4);
    }

    /* 
    // 6DoF transformation 
    transformRobotBase() {
       tempMatrix4rot.makeRotationFromEuler(tempEuler.set(this.items.RX.getValue(), this.items.RY.getValue(), this.items.RZ.getValue(), 'ZYX')); 
       tempMatrix4.makeTranslation(tempVector3.set(this.items.X.getValue(), this.items.Y.getValue(), this.items.Z.getValue()));
       tempMatrix4.multiply(tempMatrix4rot);
// !!!zmenit nazev dilu!!!
       this.transformNode('ARON-7', tempMatrix4);
    }
    */
}

// !!!zmenit nazev instance podle modelu robotu - stejny jako nazev souboru!!!
export default StaubliTX40;