# ESP32-S3 Thermal UVC

My first project in ESP-IDF. An ESP32-S3 thermal UVC camera using the MLX90642 infrared sensor. Captures 32×24 thermal images, processes and converts them to grayscale, encodes them as JPEG, and streams the frames to a host computer over USB.

| 8-bit Grayscale (White-Hot) | 8-bit Grayscale (Black-Hot) |
| :---: | :---: |
| ![whitehot](pics/whitehot_10x.gif) | ![blackhot](pics/blackhot_10x.gif) |

| Ironbow | Rainbow |
| :---: | :---: |
| ![ironbow](pics/ironbow_10x.gif) | ![rainbow](pics/rainbow_10x.gif) |

## Credits

[MLX90642 Driver by Melexis](https://github.com/melexis/mlx90642-library)
