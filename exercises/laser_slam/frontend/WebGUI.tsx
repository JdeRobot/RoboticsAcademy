import WebGUIContainer, {
  connectApplication,
} from "Components/exercise/WebGUIContainer";
import WebGUIImage from "Components/exercise/WebGUIImage";
import { states } from "jderobot-commsmanager";
import { useRef, useState } from "react";
import { addToPath, updatePath } from "./helpers/showImageVisual";
import RobotGreen from "./resources/robot_green.svg";
import RobotRed from "./resources/robot_red.svg";

import intelLab from "./resources/intel_lab_map.png";

import "./css/GUICanvas.css";

// Size of the map image in pixels, the user map has the same size
const mapWidth = 590;
const mapHeight = 590;

function WebGUI() {
  const [realPose, setRealPose] = useState<number[] | undefined>(undefined);
  const [userPose, setUserPose] = useState<number[] | undefined>(undefined);
  const [realPath, setRealPath] = useState<string>("");
  const [particles, setParticles] = useState<number[][]>([]);
  const [userImage, setUserImage] = useState<string | undefined>(undefined);
  const canvasRef = useRef<HTMLImageElement>(null);

  let realTrail: number[][] = [];
  let realLastPose: number[] | undefined = undefined;
  let userLastPose: number[] | undefined = undefined;
  let valuesUntilValid: number = 0;

  const timeout = 40;

  // Pose in map pixels [row, column, yaw] to the screen, the user map is on the right
  const toScreen = (
    pose: number[],
    height: number,
    width: number,
    left: number,
  ) => [pose[0] * height, pose[1] * width + left, 1.57 - pose[2]];

  const resizeObserver = new ResizeObserver((entries) => {
    const img = entries[0].target;
    //or however you get a handle to the IMG
    const width = img.clientWidth / mapWidth;
    const height = img.clientHeight / mapHeight;

    updatePath(realTrail, setRealPath, height, width);

    if (realLastPose) {
      setRealPose(toScreen(realLastPose, height, width, 0));
    }

    if (userLastPose) {
      setUserPose(toScreen(userLastPose, height, width, img.clientWidth));
    }

    setParticles([]);
    valuesUntilValid = 0;
  });

  const updateCallback = (updateData: unknown) => {
    const data = updateData as any;
    const update = data.update;

    const img = canvasRef.current;
    if (img === null) {
      return;
    }
    const width = img.clientWidth / mapWidth;
    const height = img.clientHeight / mapHeight;

    if (update.real_pose) {
      const pose = update.real_pose.substring(1, update.real_pose.length - 1);
      const content = pose.split(",").map((item: string) => parseFloat(item));
      realLastPose = content;

      setRealPose(toScreen(content, height, width, 0));
      if (valuesUntilValid > timeout) {
        updatePath(realTrail, setRealPath, height, width);
        addToPath(content[0], content[1], realTrail);
      } else {
        valuesUntilValid = valuesUntilValid + 1;
      }
    }

    if (update.user_pose) {
      const pose = update.user_pose.substring(1, update.user_pose.length - 1);
      const content = pose.split(",").map((item: string) => parseFloat(item));
      userLastPose = content;

      setUserPose(toScreen(content, height, width, img.clientWidth));
    }

    if (update.particles) {
      const userParticles = JSON.parse(update.particles);
      const newParticles: number[][] = [];
      userParticles.forEach((element: number[]) => {
        newParticles.push([
          element[1] * height,
          element[0] * width + img.clientWidth,
        ]);
      });
      setParticles(newParticles);
    }

    if (update.user_map) {
      const image = JSON.parse(update.user_map);
      if (image.shape instanceof Array) {
        setUserImage(`data:image/png;base64,${image.user_map}`);
      }
    }
  };

  const stateCallback = (state: string) => {
    if (state === states.TOOLS_READY) {
      setRealPose(undefined);
      setUserPose(undefined);
      setRealPath("");
      setParticles([]);
      realTrail = [];
      realLastPose = undefined;
      userLastPose = undefined;
      setUserImage(undefined);
    }

    valuesUntilValid = 0;
  };

  connectApplication(
    updateCallback,
    stateCallback,
    () => {},
    canvasRef,
    resizeObserver,
  );

  return (
    <WebGUIContainer>
      <WebGUIImage
        reference={canvasRef}
        id="map-img"
        src={intelLab}
        style={{ left: "0" }}
      />
      <WebGUIImage src={userImage} style={{ left: "50%" }} />
      {realPose && (
        <div
          id="real-pos"
          style={{
            rotate: "z " + realPose[2] + "rad",
            top: realPose[0] - 10,
            left: realPose[1] - 10,
          }}
        >
          <img src={RobotGreen} id="real-pos" />
        </div>
      )}
      {realPath && (
        <svg
          height="100%"
          width="100%"
          xmlns="http://www.w3.org/2000/svg"
          style={{ zIndex: 2, position: "absolute" }}
        >
          <path
            xmlns="http://www.w3.org/2000/svg"
            d={realPath}
            style={{
              strokeWidth: "1px",
              strokeLinejoin: "round",
              stroke: "green",
              fill: "none",
              opacity: "0.5",
            }}
          />
        </svg>
      )}
      {particles.map((element, index) => {
        return (
          <div
            key={index}
            className="particle"
            style={{
              top: element[0] - 2,
              left: element[1] - 2,
            }}
          />
        );
      })}
      {userPose && (
        <div
          id="user-pos"
          style={{
            rotate: "z " + userPose[2] + "rad",
            top: userPose[0] - 10,
            left: userPose[1] - 10,
          }}
        >
          <img src={RobotRed} id="user-pos" />
        </div>
      )}
    </WebGUIContainer>
  );
}

export default WebGUI;
