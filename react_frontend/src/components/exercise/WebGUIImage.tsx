import React, { RefObject } from "react";
import { useAcademyTheme } from "Contexts/AcademyThemeContext";
import VideocamOffOutlinedIcon from "@mui/icons-material/VideocamOffOutlined";
import { StyledImageContainer } from "Styles/exercise/WebGUIImage.styles";

/**
 * Show the image or a placeholder if src is empty. Set fit to keep the entire
 * image visible at its original aspect ratio.
 */
const WebGUIImage = ({
  style,
  id,
  reference,
  src,
  errorMsg,
  fit,
}: {
  style?: object;
  id?: string;
  reference?: RefObject<HTMLImageElement>;
  src?: string;
  errorMsg?: string;
  fit?: boolean;
}) => {
  const theme = useAcademyTheme();

  return (
    <>
      <StyledImageContainer style={style} color={theme.palette.error}>
        {src ? (
          <img
            ref={reference}
            id={id}
            src={src}
            style={fit ? { objectFit: "contain" } : {}}
          />
        ) : (
          <>
            <VideocamOffOutlinedIcon htmlColor={theme.palette.error} />
            <h3>{errorMsg ? errorMsg : "No image available"}</h3>
          </>
        )}
      </StyledImageContainer>
    </>
  );
};

export default WebGUIImage;
