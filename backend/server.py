"""
FastAPI server for the mecanum trajectory optimizer.

Endpoints:
- GET /: Serve the frontend
- POST /solve: Accept waypoints and robot params, return trajectory
- GET/POST/DELETE /projects: Project storage
- GET/POST /images: Background image storage
- GET/POST /adb: Android device sync
"""

import os
import signal
from pathlib import Path

from fastapi import FastAPI, HTTPException
from fastapi.staticfiles import StaticFiles
from fastapi.responses import FileResponse

from .routes import solve_router, projects_router, images_router, adb_router
from .config import get_projects_dir


# Create FastAPI app
app = FastAPI(
    title="Mecanum Trajectory Optimizer",
    description="Time-optimal trajectory planning for mecanum drive robots",
    version="1.0.0"
)

# Get the project root directory
PROJECT_ROOT = Path(__file__).parent.parent
FRONTEND_DIR = PROJECT_ROOT / "frontend"

# Include routers
app.include_router(solve_router)
app.include_router(projects_router)
app.include_router(images_router)
app.include_router(adb_router)


@app.get("/")
async def serve_frontend():
    """Serve the main frontend page."""
    index_path = FRONTEND_DIR / "index.html"
    if not index_path.exists():
        raise HTTPException(status_code=404, detail="Frontend not found")
    return FileResponse(index_path)


@app.on_event("startup")
async def log_config():
    """Log the active project directory on startup."""
    print(f"Project directory: {get_projects_dir()}")


@app.get("/health")
async def health_check():
    """Health check endpoint."""
    return {"status": "healthy"}


@app.post("/shutdown")
async def shutdown():
    """Gracefully shut down the server."""
    # When uvicorn is run with --reload, it spawns a reloader parent process and
    # a worker child process. os.getpid() returns the worker's PID, so sending
    # SIGTERM only to the worker leaves the reloader alive. The reloader holds
    # the port open (or respawns the worker), so the port stays in use and any
    # process waiting on the bash/uvicorn invocation (e.g. a Gradle Exec task)
    # never sees the process exit.
    #
    # Fix: kill the entire process group so both the reloader and all workers
    # receive SIGTERM and the port is released cleanly.
    os.killpg(os.getpgid(os.getpid()), signal.SIGTERM)
    return {"status": "shutting down"}


# Mount static files for frontend assets
if FRONTEND_DIR.exists():
    app.mount("/static", StaticFiles(directory=FRONTEND_DIR), name="static")


def main():
    """Run the server."""
    import uvicorn
    uvicorn.run(app, host="0.0.0.0", port=8000)


if __name__ == "__main__":
    main()
