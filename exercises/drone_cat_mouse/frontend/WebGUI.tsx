import React, { useState, useEffect, useRef } from "react";
import { states } from "jderobot-commsmanager";
import { useExercise } from "Contexts/ExerciseContext";
import WebGUIImage from "Components/exercise/WebGUIImage";
import WebGUIContainer, {
  connectApplication,
} from "Components/exercise/WebGUIContainer";

// Same airborne height the HAL and the mouse use to tell a flying drone
const AIRBORNE_Z = 1.0;
// One distance sample per second while the mouse is on the clock
const SAMPLE_PERIOD = 1.0;

// Seconds the mouse keeps fleeing on each course, as in mouse.py TIME_LIMIT
const windowFor = (world: string | undefined): number => {
  if (world?.includes("Easy")) {
    return 30;
  }
  if (world?.includes("Hard")) {
    return 90;
  }
  // The mouse falls back to the medium course when it does not know
  return 60;
};

// Full point when close, half point when near, nothing beyond
const pointsFor = (distance: number): number => {
  if (distance < 2.0) {
    return 1.0;
  }
  if (distance < 4.0) {
    return 0.5;
  }
  return 0.0;
};

interface Chase {
  distance: number;
  score: number;
  samples: number;
  window: number;
}

// Inline so the board always sits above the absolutely positioned camera images
// and stays visible although the panel layout hides what it does not know
const boardStyle = {
  position: "absolute",
  visibility: "visible",
  top: "10px",
  right: "10px",
  zIndex: 10,
  padding: "8px 12px",
  borderRadius: "6px",
  background: "rgba(0, 0, 0, 0.6)",
  color: "white",
  fontFamily: "monospace",
  fontSize: "14px",
  textAlign: "left",
  pointerEvents: "none",
} as const;

const ScoreBoard = ({ chase }: { chase: Chase }) => (
  <div id="chase-score" style={boardStyle}>
    <div style={{ fontSize: "18px", fontWeight: "bold", color: "#ff6b4a" }}>
      Score {((100 * chase.score) / chase.window).toFixed(1)} / 100
    </div>
    <div>Distance {chase.distance.toFixed(2)} m</div>
    <div style={{ color: "#ffb3a1" }}>
      {chase.samples < chase.window
        ? `${chase.window - chase.samples} s left`
        : "Finished"}
    </div>
  </div>
);

const WebGUI = () => {
  const exerciseContext = useExercise();
  const [rightImage, setRightImage] = useState<string | undefined>(undefined);
  const [leftImage, setLeftImage] = useState<string | undefined>(undefined);
  const [chase, setChase] = useState<Chase | undefined>(undefined);
  const [manager, setManager] = useState(exerciseContext.manager);
  // The callback is bound once, so the running totals live in refs
  const score = useRef(0);
  const samples = useRef(0);
  const windowSamples = useRef(0);
  const nextSample = useRef<number | undefined>(undefined);

  useEffect(() => {
    setManager(exerciseContext.manager);
  }, [exerciseContext]);

  const resetChase = () => {
    score.current = 0;
    samples.current = 0;
    windowSamples.current = 0;
    nextSample.current = undefined;
    setChase(undefined);
  };

  const updateChase = (cat: number[] | null, mouse: number[] | null) => {
    if (!cat || !mouse) {
      return;
    }
    const now = performance.now() / 1000;
    // The window opens when the mouse takes off, as its own clock does,
    // so time spent on the ground counts against the cat. It then runs to
    // the end even if they land, so an early catch keeps scoring
    if (nextSample.current === undefined) {
      if (mouse[2] < AIRBORNE_Z) {
        return;
      }
      nextSample.current = now;
      windowSamples.current = windowFor(manager?.getWorld());
    }
    const distance = Math.hypot(
      cat[0] - mouse[0],
      cat[1] - mouse[1],
      cat[2] - mouse[2],
    );
    while (
      now >= nextSample.current &&
      samples.current < windowSamples.current
    ) {
      score.current += pointsFor(distance);
      samples.current += 1;
      nextSample.current += SAMPLE_PERIOD;
    }
    setChase({
      distance,
      score: score.current,
      samples: samples.current,
      window: windowSamples.current,
    });
  };

  const updateCallback = (updateData: unknown) => {
    const data = updateData as any;
    const update = data.update;
    let image;
    if (update.image_right) {
      image = JSON.parse(update.image_right);
      if (image.image_right != "" && image.shape_right instanceof Array) {
        setRightImage(`data:image/png;base64,${image.image_right}`);
      }
    }
    if (update.image_left) {
      image = JSON.parse(update.image_left);
      if (image.image_left != "" && image.shape_left instanceof Array) {
        setLeftImage(`data:image/png;base64,${image.image_left}`);
      }
    }
    if (update.poses) {
      const poses = JSON.parse(update.poses);
      updateChase(poses.cat, poses.mouse);
    }
  };

  const stateCallback = (state: string) => {
    if (state === states.TOOLS_READY) {
      setLeftImage(undefined);
      setRightImage(undefined);
      resetChase();
    }
  };

  connectApplication(manager, updateCallback, stateCallback);

  return (
    <WebGUIContainer>
      <WebGUIImage id="left_img" style={{ left: "0" }} src={leftImage} />
      <WebGUIImage id="right_img" style={{ left: "50%" }} src={rightImage} />
      {chase && <ScoreBoard chase={chase} />}
    </WebGUIContainer>
  );
};

export default WebGUI;
