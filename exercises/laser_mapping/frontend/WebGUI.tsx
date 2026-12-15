import React, { useState, useRef } from "react";
import JSZip from "jszip";
import FileDownloadRoundedIcon from "@mui/icons-material/FileDownloadRounded";
import { contrastSelector } from "jderobot-ide-interface";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import { updatePath, addToPath } from "./helpers/showImageVisual";
import RobotRed from "./resources/robot_red.svg";
import RobotGreen from "./resources/robot_green.svg";
import RobotBlue from "./resources/robot_blue.svg";
import WebGUIImage from "Components/exercise/WebGUIImage";
import WebGUIContainer, {
  connectApplication,
} from "Components/exercise/WebGUIContainer";
import { states } from "jderobot-commsmanager";

import warehouse from "./resources/map.png";
import smallWarehouse from "./resources/small_map.png";
import udcLab from "./resources/udc_lab_map.png";

import "./css/GUICanvas.css";

// Part of the 1500x970 map canvas shown for each world, in canvas pixels
type MapView = { x: number; y: number; width: number; height: number };
const fullView: MapView = { x: 0, y: 0, width: 1500, height: 970 };
// The UDC lab is 2.4 x 4 m, so only its area of the canvas is shown
const udcLabView: MapView = { x: 692, y: 441, width: 120, height: 78 };

// Crops the user map to the view, keeping the map cells sharp
const cropToView = (
  src: string,
  view: MapView,
  setImage: (image: string) => void,
) => {
  if (view === fullView) {
    setImage(src);
    return;
  }
  const image = new Image();
  image.onload = () => {
    const canvas = document.createElement("canvas");
    canvas.width = view.width * 8;
    canvas.height = view.height * 8;
    const context = canvas.getContext("2d");
    if (context === null) {
      return;
    }
    context.imageSmoothingEnabled = false;
    context.drawImage(
      image,
      view.x,
      view.y,
      view.width,
      view.height,
      0,
      0,
      canvas.width,
      canvas.height,
    );
    setImage(canvas.toDataURL());
  };
  image.src = src;
// Packs the map that the backend exported in the Nav2 format into a zip download
const downloadMap = (file: { pgm: string; yaml: string }) => {
  const zip = new JSZip();
  zip.file("map.pgm", file.pgm, { base64: true });
  zip.file("map.yaml", file.yaml);
  zip.generateAsync({ type: "blob" }).then((content) => {
    const url = window.URL.createObjectURL(content);
    const a = document.createElement("a");
    a.style.display = "none";
    a.href = url;
    a.download = "laser_mapping_map.zip";
    document.body.appendChild(a);
    a.click();
    document.body.removeChild(a);
    window.URL.revokeObjectURL(url);
  });
};

function WebGUI() {
  const theme = useAcademyTheme();
  const [realPose, setRealPose] = useState<number[] | undefined>(undefined);
  const [noisyPose, setNoisyPose] = useState<number[] | undefined>(undefined);
  const [realPath, setRealPath] = useState<string>("");
  const [noisyPath, setNoisyPath] = useState<string>("");
  const [mapImg, setMapImg] = useState(smallWarehouse);
  const [userImage, setUserImage] = useState<string | undefined>(undefined);
  const [running, setRunning] = useState<boolean>(false);
  const [downloadHover, setDownloadHover] = useState<boolean>(false);
  const canvasRef = useRef<HTMLImageElement>(null);
  const viewRef = useRef<MapView>(fullView);

  let realTrail: number[][] = [];
  let noisyTrail: number[][] = [];
  let realLastPose: number[] | undefined = undefined;
  let noisyLastPose: number[] | undefined = undefined;
  let valuesUntilValid: number = 0;

  const timeout = 40;

  const resizeObserver = new ResizeObserver((entries) => {
    const img = entries[0].target;
    //or however you get a handle to the IMG
    const width = img.clientWidth / viewRef.current.width;
    const height = img.clientHeight / viewRef.current.height;

    updatePath(realTrail, setRealPath, height, width);
    updatePath(noisyTrail, setNoisyPath, height, width);

    if (realLastPose) {
      setRealPose([
        realLastPose[0] * height,
        realLastPose[1] * width,
        3.14 - realLastPose[2],
      ]);
    }

    if (noisyLastPose) {
      setNoisyPose([
        noisyLastPose[0] * height,
        noisyLastPose[1] * width,
        3.14 - noisyLastPose[2],
      ]);
    }

    valuesUntilValid = 0;
  });

  // Pose in canvas pixels [row, column, yaw] to the current view
  const toView = (pose: number[]) => [
    pose[0] - viewRef.current.y,
    pose[1] - viewRef.current.x,
    pose[2],
  ];

  const updateCallback = (updateData: unknown) => {
    const data = updateData as any;
    const update = data.update;

    const img = canvasRef.current;
    if (img === null) {
      return;
    }
    const width = img.clientWidth / viewRef.current.width;
    const height = img.clientHeight / viewRef.current.height;

    if (update.real_pose) {
      const pose = update.real_pose.substring(1, update.real_pose.length - 1);
      const content = toView(
        pose.split(",").map((item: string) => parseFloat(item)),
      );
      realLastPose = content;

      setRealPose([content[0] * height, content[1] * width, 3.14 - content[2]]);
      if (valuesUntilValid > timeout) {
        updatePath(realTrail, setRealPath, height, width);
        addToPath(content[0], content[1], realTrail);
      } else {
        valuesUntilValid = valuesUntilValid + 1;
      }
    }

    if (update.noisy_pose) {
      const pose = update.noisy_pose.substring(1, update.noisy_pose.length - 1);
      const content = toView(
        pose.split(",").map((item: string) => parseFloat(item)),
      );
      noisyLastPose = content;

      setNoisyPose([
        content[0] * height,
        content[1] * width,
        3.14 - content[2],
      ]);
      if (valuesUntilValid > timeout) {
        updatePath(noisyTrail, setNoisyPath, height, width);
        addToPath(content[0], content[1], noisyTrail);
      }
    }

    if (update.user_map) {
      const image = JSON.parse(update.user_map);
      if (image.shape instanceof Array) {
        cropToView(
          `data:image/png;base64,${image.user_map}`,
          viewRef.current,
          setUserImage,
        );
      }
    }

    if (update.map_file) {
      const file = JSON.parse(update.map_file);
      if (file) {
        downloadMap(file);
      }
    }
  };

  const stateCallback = (state: string) => {
    // The backend that exports the map only answers while the code runs
    setRunning(state === states.RUNNING);

    if (state === states.TOOLS_READY) {
      setRealPose(undefined);
      setNoisyPose(undefined);
      setRealPath("");
      setNoisyPath("");
      realTrail = [];
      noisyTrail = [];
      setUserImage(undefined);
    }

    valuesUntilValid = 0;
  };

  const worldCallback = (world: string) => {
    if (world.startsWith("Small")) {
        setMapImg(smallWarehouse);
      } else if (world.startsWith("UDC Lab")) {
        viewRef.current = udcLabView;
        setMapImg(udcLab);
      } else {
        viewRef.current = fullView;
        setMapImg(warehouse);
      }
  };

  connectApplication(
    updateCallback,
    stateCallback,
    worldCallback,
    canvasRef,
    resizeObserver,
  );

  const downloadBg = () => {
    return running && downloadHover
      ? theme.palette.secondary
      : theme.palette.primary;
  };

  const downloadColor = () => {
    return contrastSelector(
      theme.palette.text,
      theme.palette.darkText,
      downloadBg(),
    );
  };

  return (
    <WebGUIContainer>
      <WebGUIImage
        reference={canvasRef}
        id="map-img"
        src={mapImg}
        style={{ left: "0" }}
      />
      <WebGUIImage src={userImage} style={{ left: "50%" }} />
      {userImage && (
        <button
          disabled={!running}
          title={
            running
              ? "Download the map for Nav2 (PGM + YAML)"
              : "Run your code to download the map"
          }
          onClick={() => {
            try {
              manager?.send("gui", "download_map");
            } catch {
              /* empty */
            }
          }}
          onMouseEnter={() => setDownloadHover(true)}
          onMouseLeave={() => setDownloadHover(false)}
          style={{
            position: "absolute",
            top: 0,
            right: 0,
            display: "flex",
            alignItems: "center",
            gap: "6px",
            padding: "10px",
            fontSize: "16px",
            color: downloadColor(),
            background: downloadBg(),
            border: "none",
            borderBottomLeftRadius: theme.viewRoundness,
            zIndex: 4,
            margin: 0,
            cursor: running ? "pointer" : "default",
            opacity: running ? 1 : 0.5,
          }}
        >
          <FileDownloadRoundedIcon
            htmlColor={downloadColor()}
            fontSize="small"
          />
          Map
        </button>
      )}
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
      {noisyPose && (
        <div
          id="noisy-pos"
          style={{
            rotate: "z " + noisyPose[2] + "rad",
            top: noisyPose[0] - 10,
            left: noisyPose[1] - 10,
          }}
        >
          <img src={RobotBlue} id="noisy-pos" />
        </div>
      )}
      {noisyPath && (
        <svg
          height="100%"
          width="100%"
          xmlns="http://www.w3.org/2000/svg"
          style={{ zIndex: 2, position: "absolute" }}
        >
          <path
            xmlns="http://www.w3.org/2000/svg"
            d={noisyPath}
            style={{
              strokeWidth: "1px",
              strokeLinejoin: "round",
              stroke: "blue",
              fill: "none",
              opacity: "0.5",
            }}
          />
        </svg>
      )}
    </WebGUIContainer>
  );
}

export default WebGUI;
