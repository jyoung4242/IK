// main.ts
import { BoneChain, DebugRenderer, ForwardKinematicsSolver, IKSolver, makeBone } from "./kinematics";
import "./style.css";

import { Engine, DisplayMode, vec, Color, ExcaliburGraphicsContext } from "excalibur";

const game = new Engine({
  width: 800, // the width of the canvas
  height: 600, // the height of the canvas
  displayMode: DisplayMode.Fixed, // the display mode
  pixelArt: true,
});

const scene = game.currentScene;

// ---------------------------------------------------------------------------
// 1. Create actors and bones
//    Chain origin sits at screen center-left
// ---------------------------------------------------------------------------

const ORIGIN = vec(150, 300);

/**
 * makeBone() creates an ex.Actor with the right pivot/size,
 * adds it to the scene, and wraps it in a Bone.
 */
const shoulder = makeBone(scene, {
  name: "shoulder",
  pos: ORIGIN.clone(),
  length: 80,
  localRotation: 0,
  color: Color.fromHex("#e63946"),
  constraint: { min: -Math.PI * 0.8, max: Math.PI * 0.8 },
});

const upperArm = makeBone(scene, {
  name: "upperArm",
  pos: ORIGIN.clone(), // will be overridden by FK
  length: 80,
  localRotation: 0,
  color: Color.fromHex("#f4a261"),
  constraint: { min: -Math.PI * 0.75, max: Math.PI * 0.75 },
  stiffness: 0.9,
});

const forearm = makeBone(scene, {
  name: "forearm",
  pos: ORIGIN.clone(),
  length: 60,
  localRotation: 0,
  color: Color.fromHex("#2a9d8f"),
  constraint: { min: -Math.PI * 0.6, max: Math.PI * 0.6 },
  stiffness: 0.85,
});

const hand = makeBone(scene, {
  name: "hand",
  pos: ORIGIN.clone(),
  length: 40,
  localRotation: 0,
  color: Color.fromHex("#e9c46a"),
  stiffness: 1.0,
});

shoulder.addChild(upperArm);
upperArm.addChild(forearm);
forearm.addChild(hand);

const armChain = new BoneChain([shoulder, upperArm, forearm, hand]);

const poleVec = vec(ORIGIN.x + 200, ORIGIN.y - 120);

const ikSolver = new IKSolver(armChain, {
  algorithm: "FABRIK",
  maxIterations: 20,
  tolerance: 1.0,
  poleVector: poleVec,
});

const debugRenderer = new DebugRenderer(game, armChain, {
  boneColor: Color.fromHex("#00ff99"),
  jointColor: Color.fromHex("#ffffff"),
  targetColor: Color.fromHex("#ff4466"),
  showAngles: false,
});

let mouseTarget = vec(ORIGIN.x + armChain.totalLength * 0.7, ORIGIN.y);

game.input.pointers.primary.on("move", evt => {
  mouseTarget = evt.worldPos;
});

game.on("preupdate", () => {
  // IK: rotate bones to reach mouse
  ikSolver.solve(mouseTarget);

  // FK: propagate world transforms down the hierarchy and sync actors
  ForwardKinematicsSolver.solve(shoulder);

  // Inside your preupdate, after solver runs:
  const converged = ikSolver.solve(mouseTarget);
  (window as any).ikControlsAck?.({
    converged,
    tipDist: armChain.tip.endPosition.distance(mouseTarget),
    iterations: ikSolver.maxIterations,
  });
});

game.on("postdraw", evt => {
  debugRenderer.draw(evt.ctx, mouseTarget);
  // pole vector indicator still here if you want it:
  evt.ctx.drawCircle(poleVec, 5, Color.fromHex("#8888ff"));
  evt.ctx.drawLine(shoulder.startPosition, poleVec, Color.fromHex("#8888ff44"), 1);
});

ForwardKinematicsSolver.solve(shoulder);

//@ts-ignore
window.addEventListener("ik-params", (e: CustomEvent) => {
  const p = e.detail;
  //@ts-ignore
  ikSolver.algorithm = p.algorithm; // 'FABRIK' | 'CCD'
  //@ts-ignore
  ikSolver.maxIterations = p.solver.maxIterations;
  //@ts-ignore
  ikSolver.tolerance = p.solver.tolerance;
  ikSolver.poleVector = p.poleVector.enabled
    ? vec(shoulder.startPosition.x + p.poleVector.offsetX, shoulder.startPosition.y + p.poleVector.offsetY)
    : undefined;

  debugRenderer.showAngles = p.debug.showAngles;
  debugRenderer.showRing = p.debug.showRing;

  p.bones.forEach((b: any, i: any) => {
    armChain.bones[i].length = b.length;
    armChain.bones[i].stiffness = b.stiffness;
    armChain.bones[i].constraint = { min: -b.constraintRad, max: b.constraintRad };
  });
});

await game.start();

console.log("Kinematics demo running. Move mouse to control the arm.");
console.log(`Chain total reach: ${armChain.totalLength}px`);
console.log(`Bones: ${armChain.bones.map(b => b.actor.name).join(" → ")}`);
