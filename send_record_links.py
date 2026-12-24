#!/usr/bin/env python3
"""Email the recording's Cloudflare live-view link.

Configuration lives in two plain-text places at the repository root:

  email_credentials
      sender_email = "you@gmail.com"
      sender_password = "your_16_character_app_password"

  recivers/
      One or more regular files containing recipient addresses.  Addresses
      may be separated by newlines, spaces, commas or semicolons; lines
      starting with # (and text after #) are ignored.  Example:
          first@example.com
          second@example.com

If sender_email or sender_password is empty/missing, or no valid recipients
are found, nothing is sent (exit 0, clear message).  The trycloudflare URL is
always printed by start_record.sh before this helper is called.

Only the Python 3 standard library is used (smtplib / Gmail SMTP).  The
password is never printed or included in errors.  Exit status: 0 = sent or
intentionally skipped, 1 = SMTP failure, 2 = invalid invocation.
"""

from __future__ import print_function

import argparse
import os
import re
import smtplib
import ssl
import socket
import sys
from email.mime.text import MIMEText
from email.utils import formatdate, make_msgid

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_CREDENTIALS = os.path.join(HERE, "email_credentials")
DEFAULT_RECIPIENTS_DIR = os.path.join(HERE, "recivers")
EMAIL_RE = re.compile(r"^[A-Za-z0-9._%+\-]+@[A-Za-z0-9.\-]+\.[A-Za-z]{2,}$")


def log(message):
    print("email: %s" % message)
    sys.stdout.flush()


def _unquote(value):
    value = value.strip()
    if len(value) >= 2 and value[0] == value[-1] and value[0] in ("'", '"'):
        return value[1:-1].strip()
    return value


def parse_credentials(path):
    """Parse `key = value` lines.  Missing file -> {}."""
    values = {}
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as fh:
            for raw in fh:
                line = raw.rstrip("\r\n").strip()
                if not line or line.startswith("#"):
                    continue
                if line.lower().startswith("export "):
                    line = line[7:].strip()
                if "=" not in line:
                    continue
                key, val = line.split("=", 1)
                key = key.strip().lower()
                values[key] = _unquote(val)
    except (OSError, IOError):
        return {}
    return values


def load_recipients(directory):
    """Read every regular file in `directory`; return (valid, invalid)."""
    valid = []
    invalid = []
    seen = set()
    try:
        names = sorted(os.listdir(directory))
    except OSError:
        return valid, invalid
    for name in names:
        if name.startswith("."):
            continue
        path = os.path.join(directory, name)
        if not os.path.isfile(path):
            continue
        try:
            with open(path, "r", encoding="utf-8", errors="replace") as fh:
                text = fh.read()
        except (OSError, IOError):
            continue
        if text.startswith("\ufeff"):
            text = text[1:]
        for raw in text.splitlines():
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            for token in re.split(r"[,;\s]+", line):
                token = token.strip().strip("<>").strip()
                if not token:
                    continue
                if EMAIL_RE.match(token):
                    low = token.lower()
                    if low not in seen:
                        seen.add(low)
                        valid.append(token)
                else:
                    invalid.append(token)
    return valid, invalid


def build_body(cloudflare_url, session, hostname):
    lines = [
        "Dear Sir/Madam,",
        "",
        "Please click the following link to view the live feed of Livox MID-360S",
        "",
        cloudflare_url or "(Cloudflare URL not available)",
        "",
    ]
    if hostname:
        lines.append("Host:           %s" % hostname)
    if session:
        lines.append("Session folder: %s" % session)
    lines.append("")
    lines.append("The Cloudflare URL is a temporary public link; keep it private.")
    lines.append("")
    lines.append("--")
    lines.append("Truly, K.Rajesh")
    return "\n".join(lines) + "\n"


def send_one(sender, password, recipient, msg_text, subject, timeout,
             smtp_host, smtp_port):
    """Send via Gmail SMTP (587 STARTTLS, fallback 465 SSL)."""
    last_error = None
    ports = []
    if smtp_port:
        ports.append((smtp_port, smtp_port == 465))
    else:
        ports = [(587, False), (465, True)]
    for port, use_ssl in ports:
        try:
            if use_ssl:
                context = ssl.create_default_context()
                server = smtplib.SMTP_SSL(smtp_host, port, timeout=timeout,
                                          context=context)
            else:
                server = smtplib.SMTP(smtp_host, port, timeout=timeout)
            try:
                server.ehlo()
                if not use_ssl:
                    server.starttls(
                        context=ssl.create_default_context())
                    server.ehlo()
                server.login(sender, password)
                msg = MIMEText(msg_text, "plain", "utf-8")
                msg["Subject"] = subject
                msg["From"] = sender
                msg["To"] = recipient
                msg["Date"] = formatdate(localtime=True)
                msg["Message-ID"] = make_msgid()
                server.sendmail(sender, [recipient], msg.as_string())
            finally:
                try:
                    server.quit()
                except Exception:
                    try:
                        server.close()
                    except Exception:
                        pass
            return True, None
        except smtplib.SMTPAuthenticationError:
            # Same credentials on both ports; do not retry and risk a lockout.
            return False, "SMTP authentication failed (check sender_email and app password)"
        except (smtplib.SMTPException, socket.error, OSError, ssl.SSLError) as exc:
            last_error = "%s (port %d)" % (exc, port)
            continue
    return False, last_error or "SMTP send failed"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--credentials", default=os.environ.get(
        "LIDAR_EMAIL_CREDENTIALS", DEFAULT_CREDENTIALS))
    ap.add_argument("--recipients-dir", default=os.environ.get(
        "LIDAR_EMAIL_RECIPIENTS_DIR", DEFAULT_RECIPIENTS_DIR))
    ap.add_argument("--cloudflare-url", default="")
    ap.add_argument("--local-url", default="")
    ap.add_argument("--lan-url", default="")
    ap.add_argument("--session", default="")
    ap.add_argument("--hostname", default=socket.gethostname())
    ap.add_argument("--started-at", default="")
    ap.add_argument("--smtp-host", default="smtp.gmail.com")
    ap.add_argument("--smtp-port", type=int, default=0)
    ap.add_argument("--timeout", type=float, default=15.0)
    ap.add_argument("--dry-run", action="store_true",
                    help="parse config and print what would happen; no SMTP")
    args = ap.parse_args(argv)

    creds = parse_credentials(args.credentials)
    sender = (creds.get("sender_email") or "").strip()
    password = creds.get("sender_password") or ""
    if not sender or not password.strip():
        log("skipped (sender_email/sender_password empty or missing in %s); "
            "no email sent" % args.credentials)
        return 0
    recipients, invalid = load_recipients(args.recipients_dir)
    if invalid:
        log("ignored %d invalid recipient token(s) in %s" % (
            len(invalid), args.recipients_dir))
    if not recipients:
        log("skipped (no valid recipient addresses in %s); no email sent" % (
            args.recipients_dir))
        return 0

    subject = "Lidar recording link"
    body = build_body(args.cloudflare_url, args.session, args.hostname)
    if args.dry_run:
        log("dry-run: would send to %d recipient(s): %s" % (
            len(recipients), ", ".join(recipients)))
        log("dry-run: subject=%s" % subject)
        if args.cloudflare_url:
            log("dry-run: Cloudflare URL=%s" % args.cloudflare_url)
        return 0

    sent = []
    failed = []
    for recipient in recipients:
        ok, err = send_one(sender, password, recipient, body, subject,
                           args.timeout, args.smtp_host, args.smtp_port)
        if ok:
            sent.append(recipient)
        else:
            failed.append((recipient, err))
    if sent:
        log("sent to %d recipient(s): %s" % (len(sent), ", ".join(sent)))
    for recipient, err in failed:
        log("failed for %s: %s" % (recipient, err))
    return 0 if not failed else 1


if __name__ == "__main__":
    sys.exit(main())
