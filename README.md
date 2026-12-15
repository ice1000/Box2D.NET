![Box2D Logo](https://raw.githubusercontent.com/ikpil/ikpil/refs/heads/main/img/box2d_logo.svg)

# Box2D.NET

This is a fork of the [original Box2D.Net project].

How does this project compare to the original?

- This project (as of the last commit time of this README) is up to date with the original box2d repository
  except that I did not add large worlds (double precision coordinates).
- Snapshots and recordings are supported, but their binary format is not compatible with the C version.
  The replay viewer sample is not ported.
- I try to get SIMD working in this project. It should be on-par with the C version as far as I know.
- I will not keep .netstandard2.1 support, and use .net10 instead. This makes everything easier, especially when it comes to SIMD support.
- The original has no signal of using AI, while my fork is AI-assisted. If you are allergic to AI, you may stick to the original project.

---

[![GitHub License](https://img.shields.io/github/license/ice1000/Box2D.NET?style=for-the-badge)](https://github.com/ice1000/Box2D.NET/blob/main/LICENSE)
[![NuGet Version](https://img.shields.io/nuget/vpre/Box2D.NET.Fork?style=for-the-badge&logo=nuget)](https://www.nuget.org/packages/Box2D.NET.Fork)
[![NuGet Downloads](https://img.shields.io/nuget/dt/Box2D.NET.Fork?style=for-the-badge&logo=nuget)](https://www.nuget.org/packages/Box2D.NET.Fork)

Everything else you should refer to the [original Box2D.Net project].

[original Box2D.Net project]: https://github.com/ikpil/Box2D.NET
