package com.mbsystem.MBSystem.service.ap;

import com.mbsystem.MBSystem.domain.Ap;
import com.mbsystem.MBSystem.dto.LocationResponse;
import com.mbsystem.MBSystem.dto.RssiScanRequest;
import com.mbsystem.MBSystem.repository.ap.ApRepository;
import lombok.RequiredArgsConstructor;
import org.springframework.messaging.simp.SimpMessagingTemplate;
import org.springframework.stereotype.Service;

import java.util.List;
import java.util.stream.Collectors;

@Service
@RequiredArgsConstructor
public class LocationService {

  private final ApRepository apRepository;
  private final SimpMessagingTemplate messagingTemplate;

  private static final double TX_POWER_1M = -45.0;
  private static final double N_CONSTANT = 2.5;

  public double[] calculateUserLocation(List<RssiScanRequest> scanRequests) {
    if (scanRequests.size() < 3) {
      throw new IllegalArgumentException("삼변측량을 위해 최소 3개의 AP 데이터가 필요합니다.");
    }

    Long moduleNum = scanRequests.get(0).getModuleNum();
    Long placeId = scanRequests.get(0).getPlaceId();

    List<double[]> points = scanRequests.stream()
        .limit(3)
        .map(request -> {
          Ap ap = apRepository.findBySsidAndPlaceId(request.getSsid(), request.getPlaceId())
              .orElseThrow(() -> new RuntimeException("등록되지 않은 AP: " + request.getSsid()));

          double distance = rssiToDistance(request.getRssi());
          return new double[]{ap.getXCoordinate(), ap.getYCoordinate(), distance};
        })
        .collect(Collectors.toList());

    double[] location = trilateration(points.get(0), points.get(1), points.get(2));

    messagingTemplate.convertAndSend(
        "/topic/location/" + placeId + "/" + moduleNum,
        new LocationResponse(moduleNum, placeId, location[0], location[1])
    );

    return location;
  }

  private double rssiToDistance(double rssi) {
    return Math.pow(10, (TX_POWER_1M - rssi) / (10 * N_CONSTANT));
  }

  private double[] trilateration(double[] p1, double[] p2, double[] p3) {
    double x1 = p1[0], y1 = p1[1], d1 = p1[2];
    double x2 = p2[0], y2 = p2[1], d2 = p2[2];
    double x3 = p3[0], y3 = p3[1], d3 = p3[2];

    double A = 2 * (x2 - x1);
    double B = 2 * (y2 - y1);
    double C = Math.pow(d1, 2) - Math.pow(d2, 2) - Math.pow(x1, 2) + Math.pow(x2, 2) - Math.pow(y1, 2) + Math.pow(y2, 2);

    double D = 2 * (x3 - x2);
    double E = 2 * (y3 - y2);
    double F = Math.pow(d2, 2) - Math.pow(d3, 2) - Math.pow(x2, 2) + Math.pow(x3, 2) - Math.pow(y2, 2) + Math.pow(y3, 2);

    double userX = (C * E - F * B) / (A * E - D * B);
    double userY = (A * F - D * C) / (A * E - D * B);

    return new double[]{userX, userY};
  }
}
