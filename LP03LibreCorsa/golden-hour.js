// Adapted from LibreCorsa's golden-hour-environment.ts, MIT, Copyright 2026 KhazP.
// Upstream revision 0b3dbd9b102dc318ff7e98cce9cbf328fab5e879.

import * as THREE from 'three';
import { Sky } from 'three/addons/objects/Sky.js';
import { SunLight } from 'three/addons/lights/SunLight.js';

const EXPOSURE = 1.15;

export function configureRenderer(renderer) {
  renderer.toneMapping = THREE.AgXToneMapping;
  renderer.toneMappingExposure = EXPOSURE;
  renderer.setPixelRatio(Math.min(window.devicePixelRatio, 1.5));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  renderer.outputColorSpace = THREE.SRGBColorSpace;
}

export function createGoldenHourEnvironment(scene, renderer) {
  const sunDirection = new THREE.Vector3().setFromSphericalCoords(
    1, THREE.MathUtils.degToRad(90 - 14), THREE.MathUtils.degToRad(127),
  );
  const sky = new Sky();
  sky.scale.setScalar(4500);
  sky.frustumCulled = false;
  sky.renderOrder = 1000;
  const { uniforms } = sky.material;
  uniforms.turbidity.value = 2.8;
  uniforms.rayleigh.value = 1.8;
  uniforms.mieCoefficient.value = 0.005;
  uniforms.mieDirectionalG.value = 0.8;
  uniforms.cloudCoverage.value = 0;
  uniforms.showSunDisc.value = 1;
  uniforms.sunPosition.value.copy(sunDirection);
  uniforms.skyRadianceScale = { value: 0.15 };
  sky.material.fog = false;
  sky.material.fragmentShader = ('uniform float skyRadianceScale;\n' + sky.material.fragmentShader)
    .replace('( 760.0 * sundisc ) * min( vSunE * Fex, 80.0 )',
      'min( ( 760.0 * sundisc ) * min( vSunE * Fex, 80.0 ), vec3( 30.0 ) )')
    .replace('vec4( texColor, 1.0 )', 'vec4( texColor * skyRadianceScale, 1.0 )');

  const bakeScene = new THREE.Scene();
  bakeScene.add(sky);
  const baker = new THREE.PMREMGenerator(renderer);
  uniforms.showSunDisc.value = 0;
  scene.environment = baker.fromScene(bakeScene).texture;
  uniforms.showSunDisc.value = 1;
  baker.dispose();
  scene.add(sky);
  scene.fog = new THREE.FogExp2(0xe8c6a0, 0.00035);
  scene.add(new THREE.HemisphereLight(0xc4d8ee, 0x6b6a3a, 0.13));
  const sun = new SunLight(0xffebd6, 5);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  sun.shadow.camera.near = 1;
  sun.shadow.camera.far = 250;
  sun.shadow.bias = -0.0004;
  sun.shadow.normalBias = 0.04;
  sun.shadow.radius = 2.5;
  sun.position.copy(sunDirection).multiplyScalar(220);
  scene.add(sun);

  return { update: (camera) => sky.position.copy(camera.position) };
}
