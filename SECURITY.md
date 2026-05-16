# Security Notes

This repository must not contain real API keys, tokens, passwords, WiFi passwords, or private credentials.

## Never commit

- `.env`
- OpenAI API keys
- Groq API keys
- Tavily API keys
- Pushover user keys or app tokens
- WiFi passwords
- SSH keys
- GitHub tokens

## Correct approach

Use `.env.example` as the template.

Create a local `.env` file on the Raspberry Pi:

```bash
cp .env.example .env
nano .env
