package com.mbsystem.MBSystem.service.ap;

import com.mbsystem.MBSystem.domain.Ap;
import com.mbsystem.MBSystem.dto.LocationResponse;
import com.mbsystem.MBSystem.dto.RssiScanRequest;
import com.mbsystem.MBSystem.repository.ap.ApRepository;
import lombok.RequiredArgsConstructor;
import org.springframework.messaging.simp.SimpMessagingTemplate;
import org.springframework.stereotype.Service;

import java.util.Comparator;
import java.util.List;

@Service
@RequiredArgsConstructor
public class LocationService {

    private final ApRepository apRepository;
    private final SimpMessagingTemplate messagingTemplate;

    // RSSI 모델 파라미터 (환경에 맞게 튜닝 필요)
    private static final double TX_POWER_1M = -50.0;
    private static final double N_CONSTANT = 2.2;

    // -----------------------------
    // 메인 진입
    // -----------------------------
    public double[] calculateUserLocation(List<RssiScanRequest> scanRequests) {

        if (scanRequests == null || scanRequests.size() < 3) {
            throw new IllegalArgumentException("최소 3개 AP 필요");
        }

        Long placeId = scanRequests.get(0).getPlaceId();
        Long moduleNum = scanRequests.get(0).getModuleNum();

        // 1️⃣ RSSI 강한 순으로 정렬 (노이즈 제거 핵심)
        List<RssiScanRequest> topApList = scanRequests.stream()
                .sorted(Comparator.comparingDouble(RssiScanRequest::getRssi).reversed())
                .limit(5) // 3~5개 추천
                .toList();

        // 2️⃣ AP → 거리 변환 + 좌표 매핑
        List<Anchor> anchors = topApList.stream()
                .map(req -> {
                    Ap ap = apRepository.findBySsidAndPlaceId(req.getSsid(), req.getPlaceId())
                            .orElseThrow(() -> new RuntimeException("등록되지 않은 AP: " + req.getSsid()));

                    double distance = rssiToDistance(req.getRssi());

                    return new Anchor(
                            ap.getXCoordinate(),
                            ap.getYCoordinate(),
                            distance,
                            req.getRssi()
                    );
                })
                .toList();

        // 3️⃣ Least Squares 삼변측량
        double[] location = leastSquaresTrilateration(anchors);

        // 4️⃣ WebSocket 전송
        messagingTemplate.convertAndSend(
                "/topic/location/" + placeId + "/" + moduleNum,
                new LocationResponse(moduleNum, placeId, location[0], location[1])
        );

        return location;
    }

    // -----------------------------
    // RSSI → 거리 변환
    // -----------------------------
    private double rssiToDistance(double rssi) {
        return Math.pow(10, (TX_POWER_1M - rssi) / (10 * N_CONSTANT));
    }

    // -----------------------------
    // 핵심: Least Squares Trilateration
    // -----------------------------
    private double[] leastSquaresTrilateration(List<Anchor> apList) {

        int n = apList.size();

        Anchor ref = apList.get(0);

        double[][] A = new double[n - 1][2];
        double[] B = new double[n - 1];

        for (int i = 1; i < n; i++) {

            Anchor ap = apList.get(i);

            A[i - 1][0] = 2 * (ap.x - ref.x);
            A[i - 1][1] = 2 * (ap.y - ref.y);

            B[i - 1] =
                    (ref.d * ref.d)
                            - (ap.d * ap.d)
                            - (ref.x * ref.x)
                            + (ap.x * ap.x)
                            - (ref.y * ref.y)
                            + (ap.y * ap.y);
        }

        return solveNormalEquation(A, B);
    }

    // -----------------------------
    // (AᵀA)⁻¹ AᵀB
    // -----------------------------
    private double[] solveNormalEquation(double[][] A, double[] B) {

        double a11 = 0, a12 = 0, a22 = 0;
        double b1 = 0, b2 = 0;

        for (int i = 0; i < A.length; i++) {

            double x = A[i][0];
            double y = A[i][1];

            a11 += x * x;
            a12 += x * y;
            a22 += y * y;

            b1 += x * B[i];
            b2 += y * B[i];
        }

        double det = a11 * a22 - a12 * a12;

        if (Math.abs(det) < 1e-8) {
            throw new RuntimeException("삼변측량 불안정 (AP 배치 문제)");
        }

        double inv11 = a22 / det;
        double inv12 = -a12 / det;
        double inv21 = -a12 / det;
        double inv22 = a11 / det;

        double x = inv11 * b1 + inv12 * b2;
        double y = inv21 * b1 + inv22 * b2;

        return new double[]{x, y};
    }

    // -----------------------------
    // 내부 모델
    // -----------------------------
    private static class Anchor {
        double x;
        double y;
        double d;
        double rssi;

        Anchor(double x, double y, double d, double rssi) {
            this.x = x;
            this.y = y;
            this.d = d;
            this.rssi = rssi;
        }
    }
}