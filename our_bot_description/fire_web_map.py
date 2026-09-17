#!/usr/bin/env python3
"""
fire_web_map.py
Reads fire prediction GeoJSON and opens an interactive Folium map in the browser.
Run this standalone — does not require ROS2.

Install: pip3 install folium
Run:     python3 fire_web_map.py
"""
import json
import math
import os
import webbrowser
import folium
from folium import plugins

GEOJSON_PATH = "/home/chakku/fire_prediction.geojson"
OUTPUT_HTML  = "/home/chakku/fire_map.html"


def compute_centroid(coords):
    lons = [c[0] for c in coords]
    lats = [c[1] for c in coords]
    return sum(lats) / len(lats), sum(lons) / len(lons)


def main():
    with open(GEOJSON_PATH, 'r') as f:
        data = json.load(f)

    coords     = data['geometry']['coordinates'][0]
    confidence = data.get('properties', {}).get('confidence', 1.0)
    pred_time  = data.get('properties', {}).get('prediction_time', 'unknown')

    center_lat, center_lon = compute_centroid(coords)

    # ── Create map ────────────────────────────────────────────────────────
    m = folium.Map(
        location=[center_lat, center_lon],
        zoom_start=16,
        tiles='OpenStreetMap'
    )

    # Add satellite layer option
    folium.TileLayer(
        tiles='https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}',
        attr='Esri',
        name='Satellite',
        overlay=False,
        control=True
    ).add_to(m)

    # ── Fire polygon ──────────────────────────────────────────────────────
    polygon_coords = [[lat, lon] for lon, lat in coords]
    folium.Polygon(
        locations=polygon_coords,
        color='#ff4400',
        weight=3,
        fill=True,
        fill_color='#ff4400',
        fill_opacity=0.3,
        tooltip=f"Predicted Fire Zone<br>Confidence: {confidence:.0%}<br>Time: {pred_time}"
    ).add_to(m)

    # ── Centroid marker ───────────────────────────────────────────────────
    folium.Marker(
        location=[center_lat, center_lon],
        popup=folium.Popup(
            f"<b>🔥 Fire Zone Centroid</b><br>"
            f"Lat: {center_lat:.6f}<br>"
            f"Lon: {center_lon:.6f}<br>"
            f"Confidence: {confidence:.0%}<br>"
            f"Predicted: {pred_time}",
            max_width=250
        ),
        icon=folium.Icon(color='red', icon='fire', prefix='fa')
    ).add_to(m)

    # ── Heatmap layer ─────────────────────────────────────────────────────
    heat_points = [[lat, lon, confidence] for lon, lat in coords]
    plugins.HeatMap(
        heat_points,
        name='Heat Map',
        radius=25,
        blur=20,
        gradient={'0.4': 'yellow', '0.6': 'orange', '1.0': 'red'}
    ).add_to(m)

    # ── Info box ──────────────────────────────────────────────────────────
    info_html = f"""
    <div style="position: fixed; top: 10px; right: 10px; z-index: 1000;
                background: white; padding: 12px; border-radius: 8px;
                border: 2px solid #ff4400; font-family: Arial; min-width: 200px;">
        <h4 style="margin:0 0 8px 0; color:#ff4400;">🔥 Wildfire Prediction</h4>
        <b>Confidence:</b> {confidence:.0%}<br>
        <b>Predicted:</b> {pred_time}<br>
        <b>Source:</b> GNN Model<br>
        <b>Center:</b> {center_lat:.5f}, {center_lon:.5f}
    </div>
    """
    m.get_root().html.add_child(folium.Element(info_html))

    folium.LayerControl().add_to(m)

    # ── Save and open ─────────────────────────────────────────────────────
    m.save(OUTPUT_HTML)
    print(f"Map saved to {OUTPUT_HTML}")
    webbrowser.open(f"file://{OUTPUT_HTML}")


if __name__ == '__main__':
    main()
