import { TABLE_LENGTH, TABLE_WIDTH } from './constants';

// The table length runs left to right in the straightened image.
export function tableAxes() {
  return { horizontalCm: TABLE_LENGTH, verticalCm: TABLE_WIDTH };
}
