// SPDX-FileCopyrightText: 2026 Erin Catto
// SPDX-FileCopyrightText: 2026 Ikpil Choi(ikpil@naver.com)
// SPDX-License-Identifier: MIT

using System.Collections.Generic;

namespace Box2D.NET.Shared
{
    public class BuoyancyData
    {
        public List<B2ShapeId> shapeIds = new List<B2ShapeId>();
        public B2Plane waterPlane;
    }
}
