/**
 * @author Ondrej Severa / osevera@ntis.zcu.cz
 */

import {
  Color,
  FileLoader,
  Float32BufferAttribute,
  // DoubleSide,
  Group,
  BufferGeometry,
  Loader,
  LoaderUtils,
  Mesh,
  MeshPhongMaterial,
  Matrix4,
  Object3D,
  Scene,
  Vector3
} from '../../three.module.min.js';

import { mergeGeometries } from '../utils/BufferGeometryUtils.js';

class X3DLoader extends Loader {

  constructor(manager) {

    super(manager);

  }

  load(url, onLoad, onProgress, onError) {

    const scope = this;

    const path = (scope.path === '') ? LoaderUtils.extractUrlBase(url) : scope.path;

    const loader = new FileLoader(scope.manager);
    loader.setPath(scope.path);
    loader.setRequestHeader(scope.requestHeader);
    loader.setWithCredentials(scope.withCredentials);
    loader.load(url, function (text) {

      try {

        onLoad(scope.parse(text, path, onProgress));

      } catch (e) {

        if (onError) {

          onError(e);

        } else {

          console.error(e);

        }

        scope.manager.itemError(url);

      }

    }, onProgress, onError);

  }

  parse(data, path, onProgress) {
    const xmlParser = new DOMParser();
    const X3D = xmlParser.parseFromString(data, "application/xml");
    let progress_total = 0;
	  let progress_loaded = 0;

    let defNodes = {
      group: {},
      transform: {},
      shape: {},
      appearance: {},
      material: {},
      indexedfaceset: {},
      coordinate: {},
      viewpoint: {}
    };

    let root = X3D.getElementsByTagName('Scene')[0];

    progress_total += root.getElementsByTagName("Scene").length;
    progress_total += root.getElementsByTagName("Transform").length;
    progress_total += root.getElementsByTagName("Group").length;
    progress_total += root.getElementsByTagName("Shape").length;
    progress_total += root.getElementsByTagName("Viewpoint").length;

    let x3dScene = parseSceneNode(root);

    let result = {
      scene: x3dScene,
      x3d: {
        scene: x3dScene,
        groups: defNodes.group,
        transforms: defNodes.transform,
        shapes: defNodes.shape,
        appearances: defNodes.appearance,
        materials: defNodes.material,
        viewpoints: defNodes.viewpoint
      }
    };

    return result;

    function parseSceneNode(node) {
      let sceneNode = null;
      let recursive = true;
      let progressEnabled = false;

      switch (node.tagName) {
        case 'Scene':
          sceneNode = new Scene();
          progressEnabled = true;
          break;
        case 'Transform':
          sceneNode = parseTransform(node);
          progressEnabled = true;
          break;
        case 'Group':
          sceneNode = parseGroup(node);
          progressEnabled = true;
          break;
        case 'Shape':
          sceneNode = parseShape(node);
          progressEnabled = true;
          recursive = false;
          break;
        case 'Viewpoint':
          sceneNode = parseViewpoint(node);
          progressEnabled = true;
          recursive = false;
          break;
        default:
          progressEnabled = false;
          break;
      }
      if (onProgress && progressEnabled) {
        onProgress({
          loaded: progress_loaded++,
          total: progress_total
        });
      }
      if (recursive) {
        for (let i = 0; i < node.childNodes.length; i++) {
          let tmp = parseSceneNode(node.childNodes[i]);
          if (tmp) {
            sceneNode.add(tmp);
          }
        }
      }
      return sceneNode;
    }

    function parseArrayFromString(str_arr) {
      let arr = [];
      let tmp_str = str_arr.split(' ');
      let tmp_ind = 0;
      for (let i = 0; i < tmp_str.length; i++) {
        if (tmp_str[i] !== '') {
          arr[tmp_ind] = Number(tmp_str[i])
          tmp_ind++;
        }
      }
      return arr;
    }

    function parseTransform(node) {
      // If USE attribute is set
      if (node.getAttribute('USE')) {
        if (defNodes.transform[node.getAttribute('USE')]) {
          let result = defNodes.transform[node.getAttribute('USE')].clone();
          result.name = 'USE_' + defNodes.transform[node.getAttribute('USE')].name;
          return result;
        } else {
          console.error('DEF node for shape ' + node.getAttribute('USE') + ' is not defined!');
        }
        return null;
      }

      let transform = new Object3D();
      let attr;

      attr = node.getAttribute('DEF');
      if (attr) {
        transform.name = attr;
      }

      attr = node.getAttribute('translation');
      if (attr) {
        let pos = parseArrayFromString(attr);
        transform.position.set(pos[0], pos[1], pos[2]);
      }

      attr = node.getAttribute('scale');
      if (attr) {
        let scale = parseArrayFromString(attr);
        transform.scale.set(scale[0], scale[1], scale[2]);
      }
      attr = node.getAttribute('rotation');
      if (attr) {
        let rotation = parseArrayFromString(attr);
        transform.rotation.setFromRotationMatrix(
          new Matrix4().makeRotationAxis(
            new Vector3(rotation[0], rotation[1], rotation[2]), rotation[3])
          , transform.rotation.eulerOrder);
      }
      defNodes.transform[transform.name] = transform;

      transform.updateMatrix();
      return transform;
    }


    function parseGroup(node) {
      // If USE attribute is set
      if (node.getAttribute('USE')) {
        if (defNodes.group[node.getAttribute('USE')]) {
          let result = defNodes.group[node.getAttribute('USE')].clone();
          result.name = 'USE_' + defNodes.group[node.getAttribute('USE')].name;
          return result;
        } else {
          console.error('DEF node for group ' + node.getAttribute('USE') + ' is not defined!');
        }
        return null;
      }

      let group = new Group();
      let attr;

      attr = node.getAttribute('DEF');
      if (attr) {
        group.name = attr;
      }
      defNodes.group[group.name] = group;

      return group;
    }

    function parseViewpoint(node) {
      // If USE attribute is set
      if (node.getAttribute('USE')) {
        if (defNodes.viewpoint[node.getAttribute('USE')]) {
          let result = defNodes.viewpoint[node.getAttribute('USE')].clone();
          result.name = 'USE_' + defNodes.viewpoint[node.getAttribute('USE')].name;
          return result;
        } else {
          console.error('DEF node for viewpoint ' + node.getAttribute('USE') + ' is not defined!');
        }
        return null;
      }

      let viewpoint = new Object3D();
      let attr;

      attr = node.getAttribute('DEF');
      if (attr) {
        viewpoint.name = attr;
      }
      attr = node.getAttribute('description');
      if (attr) {
        viewpoint.userData = viewpoint.userDate || {};
        viewpoint.userData.description = attr;
      }

      attr = node.getAttribute('position');
      if (attr) {
        let pos = parseArrayFromString(attr);
        viewpoint.position.set(pos[0], pos[1], pos[2]);
      }
      attr = node.getAttribute('orientation');
      if (attr) {
        let rotation = parseArrayFromString(attr);
        viewpoint.rotation.setFromRotationMatrix(
          new Matrix4().makeRotationAxis(
            new Vector3(rotation[0], rotation[1], rotation[2]), rotation[3])
          , viewpoint.rotation.eulerOrder);
      }

      attr = node.getAttribute('fieldOfView');
      if (attr) {
        try {
          // Convert to degrees
          viewpoint.fov = Number(attr) * 180 / Math.PI;
        }
        catch (err) {
          // pass
        }
      }

      attr = node.getAttribute('zFar');
      if (attr) {
        viewpoint.far = Number(attr);
      }

      attr = node.getAttribute('zNear');
      if (attr) {
        viewpoint.near = Number(attr);
      }

      defNodes.viewpoint[viewpoint.name] = viewpoint;


      return viewpoint;
    }

    function parseShape(node) {

      // If USE attribute is set
      if (node.getAttribute('USE')) {
        if (defNodes.shape[node.getAttribute('USE')]) {
          let result = defNodes.shape[node.getAttribute('USE')].clone();
          result.name = 'USE_' + defNodes.shape[node.getAttribute('USE')].name;
          return result;
        } else {
          console.error('DEF node for shape ' + node.getAttribute('USE') + ' is not defined!');
        }
        return null;
      }

      let geometry = null, material = null;

      let ifs = node.getElementsByTagName('IndexedFaceSet');
      if (ifs.length > 1) {
        geometry = new BufferGeometry();
        for (let i = 0; i < ifs.length; i++) {
          mergeGeometries(geometry, parseIFS(ifs[i]));
        }
      } else {
        geometry = parseIFS(ifs[0]);
      }

      // Loading appearance with materials
      let appearance = node.getElementsByTagName('Appearance');
      if (appearance[0]) {
        material = parseApperance(appearance[0]);
      }

      let shape = new Mesh(geometry, material);
      shape.name = node.getAttribute('DEF');
      if (!defNodes.shape[node.getAttribute('DEF')]) {
        defNodes.shape[node.getAttribute('DEF')] = shape;
      }
      return shape;
    }


    function parseIFS(node) {
      // If USE attribute is set
      if (node.getAttribute('USE')) {
        if (defNodes.indexedfaceset[node.getAttribute('USE')]) {
          return defNodes.indexedfaceset[node.getAttribute('USE')];
        } else {
          console.error('DEF node for ifs ' + node.getAttribute('USE') + ' is not defined!');
        }
        return null;
      }

      if (node.getAttribute('containerField') == 'geometry' || node.tagName == 'IndexedFaceSet') {
        let geometry = new BufferGeometry();
        geometry.name = node.getAttribute('DEF');
        // coordIndex
        let ci = node.attributes['coordIndex'].value.split(' ');
        // loading faces from coordindex
        let tmp_ind = 0;
        let tmp_coords = [-1, -1, -1];
        let tmp_coord = NaN;

        let indices = [];

        for (let i = 0; i < ci.length; i++) {
          if (ci[i] !== "") {
            tmp_coord = Number(ci[i]);
            if (tmp_coord != -1) {
              tmp_coords[tmp_ind] = tmp_coord;
              tmp_ind++;
            } else {
              indices.push(tmp_coords[0], tmp_coords[1], tmp_coords[2]);
              tmp_ind = 0;
            }
          }
        }
        geometry.setIndex( indices );
        geometry.setAttribute( 'position', new Float32BufferAttribute( parseIFSCoordinates(node.getElementsByTagName('Coordinate')[0]), 3 ) );

        // TODO: Parse Vertex Normals, Parse Vertex Colors
        // http://www.web3d.org/files/specifications/19776-1/V3.2/index.html
        geometry.computeVertexNormals();

        defNodes.indexedfaceset[node.getAttribute('DEF')] = geometry;
        return geometry;
      } else {
        console.error('Unknown containerfield value: ' + node.attributes['containerField'].value);
      }

      return null;
    }

    function parseIFSCoordinates(node) {
      let vertices = [];

      if (node.getAttribute('USE')) {
        if (defNodes.coordinate[node.getAttribute('USE')]) {
          vertices = defNodes.coordinate[node.getAttribute('USE')];
        }
        else {
          let defNode = root.querySelector('*[DEF=' + node.getAttribute('USE') + ']');
          if (defNode) {
            vertices = parseIFSCoordinates(defNode);
            console.debug('DEF node for coordinates ' + defNode.getAttribute('USE') + ' is not defined! Using DEF node from root node.');
          }
          else {
            console.error('DEF node for coordinates ' + node.getAttribute('USE') + ' is not defined!');
          }
        }
        return vertices;
      }

      if (node.getAttribute('containerField') == 'coord' || node.tagName == 'Coordinate') {
        let points = node.getAttribute('point').split(' ');


        // loading vertices/points from coordindex
        let tmp_ind = 0;
        let tmp_coords = [-1, -1, -1];
        let tmp_coord = NaN;

        for (let i = 0; i < points.length; i++) {
          if (points[i] !== "") {
            tmp_coord = Number(points[i]);
            tmp_coords[tmp_ind] = tmp_coord;
            tmp_ind++;
            if (tmp_ind > 2) {
              vertices.push(tmp_coords[0], tmp_coords[1], tmp_coords[2]);
              tmp_ind = 0;
            }

          }
        }
        if (!defNodes.coordinate[node.getAttribute('DEF')]) {
          defNodes.coordinate[node.getAttribute('DEF')] = vertices;
        }
      }

      return vertices;
    }

    function parseApperance(node) {
      // TODO: Add Textures
      let material;
      if (node.getAttribute('USE')) {
        if (defNodes.appearance[node.getAttribute('USE')]) {
          material = defNodes.appearance[node.getAttribute('USE')];
          return material;
        } else {
          console.error('DEF node for appearance ' + node.getAttribute('USE') + ' is not defined!');
        }
      }
      let materialElem = node.getElementsByTagName('Material');

      if (materialElem && materialElem[0]) {
        material = parseMaterial(materialElem[0]);
        defNodes.appearance[node.getAttribute('DEF')] = material;
      }
      else {
        material = new MeshPhongMaterial();
      }
      return material;
    }

    function parseMaterial(node) {
      let material = new MeshPhongMaterial();
      if (node.getAttribute('USE')) {
        if (defNodes.material[node.getAttribute('USE')]) {
          material = defNodes.material[node.getAttribute('USE')];
        } else {
          console.error('DEF node for material ' + node.getAttribute('USE') + ' is not defined!');
        }
        return material;
      }

      if (node.getAttribute('DEF')) {
        material.name = node.getAttribute('DEF');
      }

      if (node.getAttribute('diffuseColor')) {
        material.color = parseColorFromString(node.getAttribute('diffuseColor'));
      }

      if (node.getAttribute('ambientIntensity')) {
        let intensity = Number(node.getAttribute('ambientIntensity'));
        material.ambient = material.color.clone();
        material.ambient.r *= intensity;
        material.ambient.g *= intensity;
        material.ambient.b *= intensity;
      }

      if (node.getAttribute('emissiveColor')) {
        material.emissive = parseColorFromString(node.getAttribute('emissiveColor'));
      }

      if (node.getAttribute('specularColor')) {
        material.specular = parseColorFromString(node.getAttribute('specularColor'));
      }

      if (node.getAttribute('shininess')) {
        material.shininess = 100 * Number(node.getAttribute('shininess'));
      }

      if(node.getAttribute('transparency')){
        material.opacity = 1 - Number(node.getAttribute('transparency'));
        if(Number(node.getAttribute('transparency')) > 0){
            material.transparent = true;
        }
      }

      // Default je FrontSide
      // material.side = DoubleSide;

      defNodes.material[node.getAttribute('DEF')] = material;
      return material;
    }

    function parseColorFromString(strColor) {
      let tmp_color = parseArrayFromString(strColor);
      let color = new Color(0x000000);
      color.setRGB(tmp_color[0], tmp_color[1], tmp_color[2]);
      return color;
    }

  }
}

export { X3DLoader };
