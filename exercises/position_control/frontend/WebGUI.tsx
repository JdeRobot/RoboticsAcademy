import WebGUIContainer, {
  connectApplication,
} from "Components/exercise/WebGUIContainer";
import WebGUIImage from "Components/exercise/WebGUIImage";
import { states } from "jderobot-commsmanager";
import { useState } from "react";

const WebGUI = () => {
  const [rightImage, setRightImage] = useState<string | undefined>(undefined);
  const [leftImage, setLeftImage] = useState<string | undefined>(undefined);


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
  };

  const stateCallback = (state: string) => {
    if (state === states.TOOLS_READY) {
      setLeftImage(undefined);
      setRightImage(undefined);
    }
  };

  connectApplication( updateCallback, stateCallback);

  return (
    <WebGUIContainer>
      <WebGUIImage id="left_img" style={{ left: "0" }} src={leftImage} />
      <WebGUIImage id="right_img" style={{ left: "50%" }} src={rightImage} />
    </WebGUIContainer>
  );
};

export default WebGUI;
