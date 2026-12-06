// Site settings that the team can change without touching any other file.

export default {
  // Source repository, used by every GitHub link on the page.
  repoUrl: 'https://github.com/upenn-embedded/ese5190f26-finalproject-t20',

  // Public address of this page once GitHub Pages serves it from main /docs.
  siteUrl: 'https://upenn-embedded.github.io/ese5190f26-finalproject-t20/',

  // Real demo video. Leave null until there is real footage.
  // Accepts a YouTube video id such as 'dQw4w9WgXcQ' or a path to an mp4 inside docs such as 'assets/video/demo.mp4'.
  // The video block stays hidden while this is null.
  demoVideo: null,

  // Optional poster image for the demo video, a path inside docs. A YouTube video only loads after a click.
  demoPoster: null,

  // The real demo videos on YouTube, shown in the real robot section (partials/build.html).
  // The partial holds the markup, the self hosted posters and the visible captions. A video there only gets its
  // click to load player when its id is listed here, and the title becomes the player's accessible name.
  // Nothing loads from YouTube until a visitor presses play, and then only from youtube-nocookie.com.
  demoVideos: [
    {
      id: 'q12KEWNQSCA',
      title: 'ESE 5190 Final Project Two Object Push',
      caption: 'The open build on a floor work area marked with blue and red tape, moving a paper cup and a small white cup one after the other.',
    },
    {
      id: 'w0UQLZMr3Ac',
      title: 'ESE 5190 Final Project App Demo',
      caption: 'Screen recording of the phone app: the photo of the work area, the planned routes with the GO_TO command list, and the Send screen.',
    },
  ],

  course: 'ESE 5190 Fall 2026',
  school: 'University of Pennsylvania',
  team: 'Team 20, Powerpuff Girls',
  members: ['Minwoo Park', 'Aliya Abedeen', 'Kushal Garg'],
};
