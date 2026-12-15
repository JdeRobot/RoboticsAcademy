import WebGUIContainer, { connectApplication } from "Components/exercise/WebGUIContainer";
import WebGUIImage from "Components/exercise/WebGUIImage";
import { states } from "jderobot-commsmanager";
import { useIDE } from "jderobot-ide-interface";
import { useEffect, useState } from "react";

function WebGUI() {
  const IDE = useIDE();
  const [image, setImage] = useState<string | undefined>(undefined);

  useEffect(() => {
    if (!IDE.manager) return;

    const handleKeyDown = (event: KeyboardEvent) => {
      switch (event.code) {
        case "KeyW":
          IDE.manager.send("gui", "key_w");
          break;
        case "KeyS":
          IDE.manager.send("gui", "key_s");
          break;
        case "KeyA":
          IDE.manager.send("gui", "key_a");
          break;
        case "KeyD":
          IDE.manager.send("gui", "key_d");
          break;
        case "KeyX":
          IDE.manager.send("gui", "key_x");
          break;
        case "KeyU":
          IDE.manager.send("gui", "auto");
          break;
      }
    };

    const handleKeyUp = (event: KeyboardEvent) => {
      switch (event.code) {
        case "KeyW":
          IDE.manager.send("gui", "key_w_up");
          break;
        case "KeyS":
          IDE.manager.send("gui", "key_s_up");
          break;
        case "KeyA":
          IDE.manager.send("gui", "key_a_up");
          break;
        case "KeyD":
          IDE.manager.send("gui", "key_d_up");
          break;
        case "KeyX":
          IDE.manager.send("gui", "key_x_up");
          break;
        case "KeyU":
          IDE.manager.send("gui", "auto_up");
          break;
      }
    };

    window.addEventListener("keydown", handleKeyDown);
    window.addEventListener("keyup", handleKeyUp);

    return () => {
      window.removeEventListener("keydown", handleKeyDown);
      window.removeEventListener("keyup", handleKeyUp);
    };
  }, [IDE.manager]);

  const updateCallback = (updateData: unknown) => {
    const data = updateData as any;
    const update = data.update;

    if (update.image) {
      const image = JSON.parse(update.image);
      setImage(`data:image/png;base64,${image.image}`);
    }
  };

  const stateCallback = (state: string) => {
    if (state === states.TOOLS_READY) {
      setImage(undefined);
    }
  };

  connectApplication(updateCallback, stateCallback);

  return (
    <WebGUIContainer>
      <WebGUIImage id="gui_canvas" src={image} style={{ width: "100%" }} />
    </WebGUIContainer>
  );
}

export default WebGUI;