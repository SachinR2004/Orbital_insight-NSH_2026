# ── 1. BASE IMAGE () ──────────────────────────
FROM ubuntu:22.04

# ── 2. ENVIRONMENT VARIABLES ──────────────────────────────────────────────
# Prevents Python from writing .pyc files to disk
ENV PYTHONDONTWRITEBYTECODE=1
# Prevents Python from buffering stdout/stderr (crucial for live logging)
ENV PYTHONUNBUFFERED=1
# Disables interactive prompts from apt-get (like timezone configurations)
ENV DEBIAN_FRONTEND=noninteractive

# ── 3. SYSTEM DEPENDENCIES ────────────────────────────────────────────────
# Update the Ubuntu package list and install Python 3 and pip
RUN apt-get update && \
    apt-get install -y python3 python3-pip && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

# ── 4. WORKING DIRECTORY ──────────────────────────────────────────────────
WORKDIR /app

# ── 5. PYTHON DEPENDENCIES ────────────────────────────────────────────────
# Copy only requirements first to leverage Docker's layer caching
COPY requirements.txt .
RUN pip3 install --no-cache-dir -r requirements.txt

# ── 6. APPLICATION SOURCE CODE ────────────────────────────────────────────
COPY . .

# ── 7. PORT BINDING ()) ────────────────────────
EXPOSE 8000

# ── 8. EXECUTION COMMAND ──────────────────────────────────────────────────
# Runs the main.py script which contains the Uvicorn server bound to 0.0.0.0
CMD ["python3", "main.py"]
