/**
 * Marlin 3D Printer Firmware
 * Copyright (C) 2016 MarlinFirmware [https://github.com/MarlinFirmware/Marlin]
 *
 * Based on Sprinter and grbl.
 * Copyright (C) 2011 Camiel Gubbels / Erik van der Zalm
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 */

#include "MarlinConfig.h"

#if ENABLED(MESH_BED_LEVELING)

  #include "mesh_bed_leveling.h"
  #include "Marlin.h"
  #include "serial.h"

  mesh_bed_leveling mbl;

  float mesh_bed_leveling::z_offset,
        mesh_bed_leveling::mesh_x_dist,
        mesh_bed_leveling::mesh_y_dist;

  float** mesh_bed_leveling::z_values = nullptr;
  float*  mesh_bed_leveling::index_to_xpos = nullptr;
  float*  mesh_bed_leveling::index_to_ypos = nullptr;
  
  uint8_t mesh_bed_leveling::max_points_x,
          mesh_bed_leveling::max_points_y;

  mesh_bed_leveling::mesh_bed_leveling() {
    // Init mesh dynamic size
    update_mesh_dimension(GRID_MAX_POINTS_X, GRID_MAX_POINTS_Y);

    mesh_x_dist = MESH_X_DIST;
    mesh_y_dist = MESH_Y_DIST;
    for (uint8_t i = 0; i < max_points_x; ++i)
      index_to_xpos[i] = MESH_MIN_X + i * (mesh_x_dist);
    for (uint8_t i = 0; i < max_points_y; ++i)
      index_to_ypos[i] = MESH_MIN_Y + i * (mesh_y_dist);    
    reset();
  }

  void mesh_bed_leveling::update_mesh_dimension(const uint8_t xPoints, const uint8_t yPoints) {
    // Free memory if necessary
    if (index_to_xpos != nullptr) {
      delete [] index_to_xpos;
    }
    if (index_to_ypos != nullptr) {
      delete [] index_to_ypos;
    }

    if (z_values != nullptr) {
      for (uint8_t i = 0; i < max_points_x; ++i) {
        delete [] z_values[i];
      }
      delete [] z_values;
    }

    // Allocate new indeces and matrix
    index_to_xpos = new float[xPoints];
    index_to_ypos = new float[yPoints];

    z_values = new float*[xPoints];
    for (uint8_t i = 0; i < xPoints; ++i) {
      z_values[i] = new float[yPoints];
    }

    // Set Mesh new max points (dimension in X and Y)
    max_points_x = xPoints;
    max_points_y = yPoints;
  }

  void mesh_bed_leveling::update_mesh_bed_leveling(float max_x, float max_y) {
    mesh_x_dist = (max_x - MESH_MIN_X) / (max_points_x - 1);
    mesh_y_dist = (max_y - MESH_MIN_Y) / (max_points_y - 1);
    for (uint8_t i = 0; i < max_points_x; ++i)
      index_to_xpos[i] = MESH_MIN_X + i * (mesh_x_dist);
    for (uint8_t i = 0; i < max_points_y; ++i)
      index_to_ypos[i] = MESH_MIN_Y + i * (mesh_y_dist);
    reset();
  }

  void mesh_bed_leveling::reset() {
    z_offset = 0;
    for (uint8_t x = 0; x < max_points_x; x++) {
      for (uint8_t y = 0; y < max_points_y; y++) {
        z_values[x][y] = 0;
      } 
    }
  }

  void mesh_bed_leveling::report_mesh() {
    SERIAL_PROTOCOLPGM("Num X,Y: "); SERIAL_PROTOCOL((float)max_points_x); SERIAL_PROTOCOLPGM(","); SERIAL_PROTOCOLLN((float)max_points_y);
    SERIAL_PROTOCOLPGM("Z offset: "); SERIAL_PROTOCOL_F(z_offset, 5);
    SERIAL_PROTOCOLLNPGM("\nMeasured points:");
    print_2d_array(max_points_x, max_points_y, 5,
      [](const uint8_t ix, const uint8_t iy) { return z_values[ix][iy]; }
    );
  }

#endif // MESH_BED_LEVELING
