#include <Arduino.h>
#include "esp_camera.h"
#include "esp_http_server.h"

// ====== เพิ่มบรรทัดนี้เพื่อให้ใช้ได้ใน Arduino ======
#define _STREAM_CONTENT_TYPE "multipart/x-mixed-replace;boundary=frame"
// ======================================================

// สร้าง handler สำหรับ web server
httpd_handle_t camera_httpd = NULL;

static esp_err_t stream_handler(httpd_req_t *req) {
  camera_fb_t *fb = NULL;        // ต้องมาจาก esp_camera.h
  esp_err_t res = ESP_OK;

  res = httpd_resp_set_type(req, _STREAM_CONTENT_TYPE);

  while (true) {
    fb = esp_camera_fb_get();
    if (!fb) {
      Serial.println("Camera capture failed");
      res = ESP_FAIL;
      break;
    }

    // ส่งภาพออกไป
    res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
    esp_camera_fb_return(fb);

    if (res != ESP_OK) break;
  }

  httpd_resp_send_chunk(req, NULL, 0);
  return res;
}

void startCameraServer() {
  httpd_config_t config = HTTPD_DEFAULT_CONFIG();

  httpd_uri_t stream_uri = {
    .uri       = "/",
    .method    = HTTP_GET,
    .handler   = stream_handler,
    .user_ctx  = NULL
  };

  if (httpd_start(&camera_httpd, &config) == ESP_OK) {
    httpd_register_uri_handler(camera_httpd, &stream_uri);
  }

  Serial.println("Camera HTTP server started");
}
